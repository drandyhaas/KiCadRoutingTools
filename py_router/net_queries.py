"""
Net query utilities for PCB routing.

Functions for querying pads, nets, differential pairs, and computing
MPS (Maximum Planar Subset) net ordering.
"""
from __future__ import annotations

import os
import math
import difflib
import functools
import fnmatch
import re
from collections import Counter, defaultdict
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple, Dict, Set, Union


def split_net_patterns(patterns: List[str],
                       known_net_names: Optional[Set[str]] = None) -> Tuple[List[str], List[str]]:
    """
    Split filter patterns into (include_patterns, exclude_patterns).

    A leading "!" normally marks an exclusion pattern, but the active-low net
    naming convention (e.g. !RESET, !CS, !MIX_BYPASS) means a net can legitimately
    have a name that starts with "!". To keep such nets routable by literal name
    (issue #177):

    - "\\!FOO" is an *escaped literal* -- the leading backslash is stripped and
      "!FOO" is treated as an inclusion pattern.
    - "!FOO" is an exclusion of "FOO", *unless* "!FOO" verbatim names a known net,
      in which case it is treated as a literal inclusion of that active-low net.
    - everything else is an inclusion pattern.

    Args:
        patterns: Raw filter patterns.
        known_net_names: Net names that exist on the board; a "!"-prefixed pattern
            matching one verbatim is treated as a literal include rather than an
            exclusion. Defaults to empty (every "!"-pattern is an exclusion).

    Returns:
        (include_patterns, exclude_patterns) with the leading "!"/"\\" removed.
    """
    known = known_net_names or set()
    include_patterns: List[str] = []
    exclude_patterns: List[str] = []
    for p in patterns:
        if p.startswith('\\!'):
            include_patterns.append(p[1:])       # escaped literal "!FOO"
        elif p.startswith('!') and p not in known:
            exclude_patterns.append(p[1:])       # genuine exclusion of "FOO"
        else:
            include_patterns.append(p)           # include (covers literal "!FOO" nets)
    return include_patterns, exclude_patterns


def _leaf(name: str) -> str:
    return name.rsplit('/', 1)[-1]


@functools.lru_cache(maxsize=256)
def _pattern_names_a_net(pattern: str, known: frozenset) -> bool:
    """True when PATTERN, which holds no '*' or '?', spells a net of KNOWN
    verbatim: the whole name, or (a pattern with no '/') its last sheet
    component."""
    if pattern in known:
        return True
    return '/' not in pattern and any(_leaf(n) == pattern for n in known)


def named_net(pattern: str, net_names) -> Optional[str]:
    """The ONE net a literal pattern with no path names on a board whose net
    names are `net_names`: the net of exactly that name -- or None, when the
    pattern holds '*' or '?', carries a path, or names no net whole.

    Two nets may end in one name: a global label ENABLE and a sheet's
    TEST/ENABLE, GND and a sheet-local /Expansion/GND that is a separate
    two-pad net. The name selects the net it IS; only a name no net carries
    whole takes every sheet's net ending in it (net_pattern_matches, #493:
    'GND' for /GND and /Analog/GND). A net with a path is named exactly by
    its full name already."""
    if not net_names or '/' in pattern:
        return None
    # literal_net_pattern's spelling of a name ('D[[]3]' for D[3]) is that
    # name: the fanouts and route_diff hand names on so
    bare = _GLOB_ESCAPE.sub('', pattern)
    if '*' in bare or '?' in bare:
        return None
    if '[' not in bare:
        pattern = _GLOB_ESCAPE.sub(r'\1', pattern)
    return pattern if pattern in net_names else None


def net_pattern_matches(net_name: str, pattern: str,
                        known_net_names=None) -> bool:
    """Match one net name against one fnmatch pattern, sheet-path aware (#493).

    A pattern equal to the net's name -- or, with no '/', to its last sheet
    component -- always matches, whatever it holds (#1641): KiCad names a bus
    member 'D[3]', which fnmatch reads as 'D' then a class holding '3', so the
    net's own name used to select 'D3' and never itself. With
    KNOWN_NET_NAMES (the board's net names) such a pattern is LITERAL when it
    holds no '*' or '?' and spells one of them: it then selects only the net
    it spells -- the rule expand_net_patterns has always applied to a
    '!'-pattern that names a net (#177). Without it a '[' pattern still
    globs too ('D[3]' selects 'D3' as well as 'D[3]').

    KiCad qualifies a net with the sheet it was declared on, so the board's net
    is '/GND' or '/Management Interface/VSMPS', not 'GND'. A plain
    `fnmatch(net_name, pattern)` therefore makes the unqualified spelling people
    actually write -- `--nets '*' '!GND'` -- match NOTHING, so the exclusion
    silently no-ops and the net gets routed anyway. That is issue #292
    (core1106_cam routed its plane nets as traces) and it recurred on eth_tap,
    whose step-1 fanout shipped 267 '/GND' + 171 '/3V3' segments out of 750 from
    a command that asked to exclude both.

    So: a pattern that names NO path ('GND', 'VCC*') is understood as naming the
    net itself and is matched against the trailing path component as well. A
    pattern that DOES carry a path ('/GND', '/Sheet/*') is taken literally and
    only ever full-matched, so an explicit spelling stays exact.

    With the board's net names (`net_names`), a LITERAL with no path that is a
    net's whole name names that net alone (named_net): 'ENABLE' is the global
    label ENABLE and never the sheet's TEST/ENABLE, 'GND' never also a
    sheet-local /Expansion/GND that is a separate net. Every caller that has
    the board passes them.

        net_pattern_matches('/GND', 'GND')                  -> True
        net_pattern_matches('/Analog/GND', 'GND')           -> True
        net_pattern_matches('/GND_A', 'GND')                -> False
        net_pattern_matches('/GND', '/GND')                 -> True
        net_pattern_matches('/Analog/GND', '/GND')          -> False  (path given)
        net_pattern_matches('/Expansion/GND', 'GND', {'GND', '/Expansion/GND'})
                                                            -> False  (GND is it)

    Case-SENSITIVE on every platform (#1208), as netclass membership is
    (`list_nets`): plain `fnmatch.fnmatch` applies `os.path.normcase`, which
    case-folds on Windows only, so `/*PCIE*` selected `/PCIe-M2/FB` there and
    nowhere else.
    """
    one = named_net(pattern, known_net_names)
    if one is not None:
        return net_name == one
    unqualified = '/' not in pattern and '/' in net_name
    if net_name == pattern or (unqualified and _leaf(net_name) == pattern):
        return True
    if '[' in pattern and '*' not in pattern and '?' not in pattern \
            and known_net_names is not None:
        if not isinstance(known_net_names, frozenset):
            known_net_names = frozenset(known_net_names)
        if _pattern_names_a_net(pattern, known_net_names):
            return False          # a literal name; equality was tested above
    if fnmatch.fnmatchcase(net_name, pattern):
        return True
    if unqualified:
        return fnmatch.fnmatchcase(_leaf(net_name), pattern)
    return False


def short_net_names(pcb_data) -> Dict[str, str]:
    """{net name: its short name} for every named net of the board: the name's
    last path part -- the sheet path off -- where no other net's name ends in
    that part, else the name whole. Two nets never share a short name: ENABLE
    and TEST/ENABLE are each named in full, as /IO1/RESET and /MCU/RESET are,
    while a /DDR3/SDQ5 alone of its kind is SDQ5. The ONE rule for a net named
    short -- a log line, a plan's key, the whole route's lanes (awx
    coherent_nets.net_keys)."""
    from collections import Counter
    names = [n.name for n in pcb_data.nets.values() if n.name]
    last = Counter(n.split('/')[-1] for n in names)
    return {n: n.split('/')[-1] if last[n.split('/')[-1]] == 1 else n for n in names}


#: literal_net_pattern's escape of one glob character ('[[]', '[*]', '[?]')
_GLOB_ESCAPE = re.compile(r'\[([*?\[])\]')


def literal_net_pattern(name: str) -> str:
    """A net's name as a pattern that matches that name alone: a glob
    character in it bracketed ('DATA[0]' -> 'DATA[[]0]'), so a name handed
    on to a pattern channel (--power-nets, --nets) never reads as a glob."""
    return re.sub(r'([*?\[])', r'[\1]', name)


def matches_net_filter(net_name: str, patterns: List[str], net_names=None) -> bool:
    """
    Check if a net name matches a list of filter patterns.

    Patterns can include * and ? wildcards (fnmatch style).
    Patterns starting with "!" are exclusion patterns (but see split_net_patterns
    for how active-low net names like "!RESET" stay selectable by literal name).

    Logic:
    - If there are inclusion patterns (not starting with !), net must match at least one
    - If there are exclusion patterns (starting with !), net must not match any
    - If only exclusion patterns are provided, all non-excluded nets match

    Examples:
        matches_net_filter("GND", ["*"])           -> True
        matches_net_filter("GND", ["*", "!GND"])   -> False
        matches_net_filter("VCC", ["*", "!GND"])   -> True
        matches_net_filter("NET1", ["!GND", "!VCC"]) -> True (no inclusion = match all)
        matches_net_filter("GND", ["!GND", "!VCC"])  -> False
        matches_net_filter("!RESET", ["!RESET"])     -> True (literal active-low net)
        matches_net_filter("!RESET", ["\\!RESET"])   -> True (escaped literal)

    Args:
        net_name: The net name to check
        patterns: List of patterns (may include wildcards and ! prefix for exclusion)
        net_names: The board's net names (board_net_names), so a literal names
            the net it is and not its namesakes on other sheets (named_net)

    Returns:
        True if the net should be included, False otherwise
    """
    if not patterns:
        return True  # No filter = include all

    # Treat a "!"-pattern that verbatim names the net under test as a literal
    # include, so active-low nets (!RESET, !MIX_BYPASS) match by name (issue #177).
    include_patterns, exclude_patterns = split_net_patterns(patterns, {net_name})

    # Check exclusion first: if net matches any exclude pattern, reject it
    if exclude_patterns:
        for pattern in exclude_patterns:
            if net_pattern_matches(net_name, pattern, net_names):
                return False

    # Check inclusion: if there are include patterns, must match at least one
    if include_patterns:
        for pattern in include_patterns:
            if net_pattern_matches(net_name, pattern, net_names):
                return True
        return False  # Has include patterns but didn't match any

    # No include patterns (only exclusions) and didn't match any exclusion
    return True


def board_net_names(pcb_data) -> Set[str]:
    """Every net name on the board: pcb.nets and the pads' own names (a net
    only a pad names), as expand_net_patterns collects them."""
    names = {net.name for net in pcb_data.nets.values() if net.name}
    for pads in pcb_data.pads_by_net.values():
        for pad in pads:
            if pad.net_name:
                names.add(pad.net_name)
                break
    return names


def account_net_patterns(patterns, pcb_data):
    """Each INCLUSION pattern of PATTERNS on its own, against the board's
    nets (#1815): (patterns naming no net of the board, {pattern: the nets it
    names}). An exclusion selects nothing by itself, so it is not accounted.
    Matched with `net_pattern_matches`, as `matches_net_filter` matches an
    inclusion, so a pattern counted here selects the same nets there."""
    names = sorted(board_net_names(pcb_data))
    known = set(names)
    no_net, matched = [], {}
    for p in patterns:
        inc = split_net_patterns([p], known)[0]
        if not inc:
            continue
        hit = [n for n in names if net_pattern_matches(n, inc[0], known)]
        if hit:
            matched[p] = hit
        else:
            no_net.append(p)
    return no_net, matched


def no_net_patterns_note(no_net, flag: str, commas: bool = False) -> str:
    """The line naming the NO_NET patterns of FLAG (`account_net_patterns`'
    first answer), with the accepted spellings when one holds whitespace: it
    was read as ONE pattern, since a net name may hold a space (#1553).
    COMMAS says whether FLAG also splits a token at its commas."""
    note = (f"{flag} pattern(s) matching no net of the board: "
            + ', '.join(repr(p) for p in no_net))
    spaced = [p for p in no_net if any(ch.isspace() for ch in p)]
    if spaced:
        note += (f" ({', '.join(repr(p) for p in spaced)} was read as one "
                 f"pattern holding whitespace: give each pattern its own "
                 f"argument" + (", or join them with commas" if commas else "")
                 + ")")
    return note


def literal_net_patterns(patterns: Optional[List[str]],
                         known_net_names) -> Optional[List[str]]:
    """PATTERNS with each one that spells a board net verbatim made literal.

    A pattern with no '*' or '?' that names a net of KNOWN_NET_NAMES (the
    whole name, or with no '/' its last sheet component) has its '[' written
    '[[]', so any fnmatch-based matcher selects that net and only it: a bus
    member 'D[3]' then selects itself and not 'D3' (#1641), as
    expand_net_patterns reads the same spelling. Every other pattern, and the
    '!' / '\\!' prefixes split_net_patterns reads, is passed through.
    """
    if not patterns:
        return patterns
    known = frozenset(known_net_names)

    def lit(core):
        if '[' in core and '*' not in core and '?' not in core \
                and _pattern_names_a_net(core, known):
            return core.replace('[', '[[]')
        return core

    out = []
    for p in patterns:
        if p in known:                       # a literal, '!'-named or not
            esc = lit(p)
            out.append(('\\' + esc) if esc != p and p.startswith('!') else esc)
        elif p.startswith('\\!'):              # the escaped literal '!FOO'
            out.append('\\' + lit(p[1:]))
        elif p.startswith('!'):
            out.append('!' + lit(p[1:]))
        else:
            out.append(lit(p))
    return out

from kicad_parser import PCBData, Segment, Via, Pad, length_stackup
from routing_config import GridRouteConfig, GridCoord, DiffPairNet
from chip_boundary import (
    build_chip_list, identify_chip_for_point, compute_far_side,
    compute_boundary_position, crossings_from_boundary_order
)
from routing_utils import pos_key, segment_length
from connectivity import (
    find_connected_groups, find_stub_free_ends, get_net_routing_endpoints,
    get_net_mst_segments, segments_intersect
)


@dataclass
class MPSResult:
    """Extended result from MPS net ordering with conflict and layer information."""
    ordered_ids: List[int]                                    # Ordered net IDs
    conflicts: Dict[int, Set[int]]                            # unit_id -> set of conflicting unit_ids (layer-filtered)
    unit_layers: Dict[int, Tuple[Set[str], Set[str]]]         # unit_id -> (src_layers, tgt_layers)
    unit_to_nets: Dict[int, List[int]]                        # unit_id -> [net_ids]
    unit_names: Dict[int, str]                                # unit_id -> display name
    round_assignments: Dict[int, int]                         # unit_id -> round_number (1-indexed)
    num_rounds: int
    geometric_conflicts: Dict[int, Set[int]] = None           # All crossings regardless of layer (for swap checking)


def via_height_in_length(pcb_data) -> bool:
    """Does a via's stackup height count toward a net's length on this board
    (#1731)? The board's Board Setup "use stackup height for length
    calculations", `rules.use_height_for_length_calcs` in its .kicad_pro:
    with it off, KiCad's length and skew DRC charge no via any barrel at all
    (kicad-cli 10.0.6: track length plus pad-to-die, exactly, for a via-in-pad,
    a via between two track layers and a pad-to-pad chain through vias). The
    live board's value when the GUI built `pcb_data`
    (`PCBData.use_height_for_length_calcs`), else the sibling project's, else
    KiCad's default, True."""
    live = getattr(pcb_data, 'use_height_for_length_calcs', None)
    if isinstance(live, bool):
        return live
    path = getattr(pcb_data, 'source_path', '') or ''
    if path:
        try:
            from fix_kicad_drc_settings import project_rules
            v = project_rules(path).get('use_height_for_length_calcs')
        except Exception:
            v = None
        if isinstance(v, bool):
            return v
    return True


def calculate_route_length(segments: List[Segment], vias: List[Via] = None, pcb_data=None) -> float:
    """
    Calculate the total length of a routed path.

    Args:
        segments: List of Segment objects making up the route
        vias: Optional list of Via objects for via barrel length calculation
        pcb_data: Optional PCBData with stackup info for via barrel lengths

    Returns:
        Total route length in mm (sum of all segment lengths + via barrel lengths)
    """
    total = 0.0
    for seg in segments:
        total += segment_length(seg)

    # Add via barrel lengths if pcb_data with stackup is provided, and the
    # board counts a via's height toward a length (#1731)
    if vias and pcb_data and hasattr(pcb_data, 'get_via_barrel_length') \
            and via_height_in_length(pcb_data):
        from geometry_utils import via_end_layers
        for via in vias:
            if via.layers and len(via.layers) >= 2:
                # A through via's barrel is the whole stack, whatever pair it
                # carries (found reviewing #1268).
                barrel_len = pcb_data.get_via_barrel_length(*via_end_layers(via))
                total += barrel_len

    return total


def calculate_via_barrel_length(vias: List[Via], pcb_data) -> float:
    """
    Calculate total via barrel length for a list of vias.

    Args:
        vias: List of Via objects
        pcb_data: PCBData with stackup info

    Returns:
        Total via barrel length in mm
    """
    if not vias or not pcb_data or not hasattr(pcb_data, 'get_via_barrel_length') \
            or not via_height_in_length(pcb_data):
        return 0.0      # #1731: a board that counts no via height

    from geometry_utils import via_end_layers
    total = 0.0
    for via in vias:
        if via.layers and len(via.layers) >= 2:
            total += pcb_data.get_via_barrel_length(*via_end_layers(via))
    return total


def net_copper_length(pcb_data: PCBData, net_id: int,
                      include_vias: bool = True,
                      release: Optional[str] = None) -> float:
    """Total copper length of ONE net already on a board, in mm (#489 §7).

    The supported way to ask "how long is this net?" from a parsed board --
    `calculate_route_length` takes a SEGMENT LIST, not a PCBData + net id, and
    every caller that guessed otherwise (the review-routed-board recipe did)
    raised. Sums the net's segments plus, with include_vias, its via barrels
    from the stackup, matching KiCad's measurement.

    NOTE this is TOTAL net copper, not a pin-to-pin path: on a multipoint or
    fly-by net (or one with stubs) it exceeds every actual signal path. Use
    `pin_pair_path_length` when the number has to mean electrical delay.

    With include_vias the net is measured as KiCad's length DRC measures it
    (#1313, #1432; `kicad_net_length_nm`), as the KiCad release `release`
    does -- by default `length_measure_release()`, the installed kicad-cli's.
    Without it, the plain sum of the segments. The router's own
    `calculate_route_length` is unchanged.
    """
    segments = [s for s in pcb_data.segments if s.net_id == net_id]
    if not include_vias:
        return math.fsum(segment_length(s) for s in segments)
    pads = (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id) or []
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    return kicad_net_length_nm(pcb_data, segments, vias, pads,
                               release) / _NM_PER_MM


# --- Which KiCad release the length measure reproduces (#1432) ---------------
#
# KiCad's length DRC changed what it measures within the 10.0 series
# (pcbnew/length_delay_calculation and BOARD_STACKUP::GetLayerDistance), by up
# to about one via barrel per via. The measure reproduces each release from
# LENGTH_MEASURE_OLDEST to LENGTH_MEASURE_NEWEST, gating every change on the
# release that made it, and measures as the KiCad that grades the board: the
# installed kicad-cli's release.

#: The releases whose length DRC measures differently from the one before,
#: oldest first, with what changed. A release between two of these measures
#: as the older one.
KICAD_LENGTH_CHANGES = (
    ('10.0.2', 'a via is charged half of each inner copper layer that ends '
               'its span'),
    ('10.0.4', 'a via joins every track that ends inside its pad, not only '
               'at its centre, and a run is cut at the via pad'),
    ('10.0.5', "a via's span takes in the side layer of the pad connected "
               "to it, and arcs merge into runs"),
    ('10.0.7', 'same-layer tracks merge where tracks of other layers also '
               'end'),
)
LENGTH_MEASURE_OLDEST = '10.0.0'
LENGTH_MEASURE_NEWEST = KICAD_LENGTH_CHANGES[-1][0]

_forced_release: Optional[str] = None


def _release_key(release: str) -> Tuple[int, int, int]:
    """'10.0.7' -> (10, 0, 7); a release string with fewer parts pads with 0."""
    parts = [int(p) for p in re.findall(r'\d+', release or '')[:3]]
    if not parts:
        raise ValueError(f"not a KiCad release: {release!r}")
    return tuple(parts + [0] * (3 - len(parts)))


def use_length_measure_release(release: Optional[str]) -> None:
    """Measure as KiCad `release` from now on, whichever kicad-cli is
    installed (a test, or a grade meant for a KiCad on another machine);
    None goes back to the installed kicad-cli's release."""
    global _forced_release
    if release is not None:
        _release_key(release)
    _forced_release = release


@functools.lru_cache(maxsize=None)
def installed_kicad_release() -> Optional[str]:
    """The installed kicad-cli's release (`kicad_oracle.kicad_cli_version`),
    or None without one. Read once per process."""
    try:
        from kicad_oracle import kicad_cli_version
        return kicad_cli_version()
    except Exception:                                        # noqa: BLE001
        return None


def length_measure_release(release: Optional[str] = None) -> str:
    """The KiCad release the length measure reproduces: `release`, else the
    one `use_length_measure_release` forced, else the installed kicad-cli's,
    held to the releases modelled (a newer one measures as
    LENGTH_MEASURE_NEWEST, an older one as LENGTH_MEASURE_OLDEST); with no
    kicad-cli, LENGTH_MEASURE_NEWEST."""
    want = release or _forced_release or installed_kicad_release()
    if not want:
        return LENGTH_MEASURE_NEWEST
    key = _release_key(want)
    if key > _release_key(LENGTH_MEASURE_NEWEST):
        return LENGTH_MEASURE_NEWEST
    if key < _release_key(LENGTH_MEASURE_OLDEST):
        return LENGTH_MEASURE_OLDEST
    return want


def length_measure_note() -> str:
    """One line saying which KiCad release the lengths are measured as, and
    -- when the installed kicad-cli is another release (outside the modelled
    range, or a forced release) -- which one is installed, so a verdict
    within a via barrel of a limit is read as uncertain rather than final."""
    used = length_measure_release()
    have = installed_kicad_release()
    note = (f"lengths are measured as KiCad {used} measures them (releases "
            f"{LENGTH_MEASURE_OLDEST} to {LENGTH_MEASURE_NEWEST} are modelled)")
    if not have:
        if not _forced_release:
            note += "; no kicad-cli found, so the newest modelled release"
    elif have != used:
        key = _release_key(have)
        if key > _release_key(LENGTH_MEASURE_NEWEST):
            why = ", newer than the newest release modelled"
        elif key < _release_key(LENGTH_MEASURE_OLDEST):
            why = ", older than the oldest release modelled"
        else:
            why = ""
        note += (f"; the installed kicad-cli is {have}{why} -- a net within "
                 f"about one via barrel of its limit may grade differently "
                 f"there")
    return note


# --- KiCad's LENGTH_DELAY_CALCULATION, release by release (#1313, #1432) -----
#
# KiCad's length DRC (pcbnew/drc/drc_test_provider_matched_length.cpp) feeds a
# net's tracks, arcs, vias and pads to LENGTH_DELAY_CALCULATION::
# CalculateLengthDetails with via optimisation, MergeTracks and
# OptimiseTracesInPads on. Reproduced here in integer nanometres, as KiCad
# computes it, so the 4-decimal figure it prints comes out the same:
#
#  1. Via span: the layers of the tracks that END at the via.
#     10.0.0: ends exactly at its centre. A via no track ends at keeps the
#       layers its tracks touch (one layer: from it to the via's far end;
#       none: the whole via). With one such track, a pad anchored at the via
#       centre and not on that track's layer adds its first copper layer (a
#       via-in-pad); with two or more, only the tracks' layers count.
#     10.0.4: ends anywhere inside the via pad count too, and a via no track
#       ends at is charged nothing.
#     10.0.5: the side layer of a pad connected to the via is always added
#       (an SMD or connector pad's first copper layer, a through-hole pad's
#       footprint side).
#     Fewer than two layers: no barrel.
#  2. Runs (mergeLines): two same-layer tracks whose ends meet form one run.
#     Before 10.0.7 they merge only where no other track still unmerged, on
#     any layer, ends, and before 10.0.5 an arc is never merged into a run;
#     from 10.0.7 they merge where exactly two same-layer track ends meet.
#  3. 10.0.4: a run whose first or last point lies inside a via pad is cut at
#     the pad edge and measured to the via centre (OptimiseTraceInVia).
#  4. Every release: a run that ends at a pad's anchor is cut where it leaves
#     the pad's outline polygon (ERROR_INSIDE: a circle is at least 16
#     inscribed sides) and measured to the anchor (OptimiseTraceInPad).
#  5. The via is charged BOARD_STACKUP::GetLayerDistance(first, last): the
#     stackup between them, from 10.0.2 with half of each INNER copper layer
#     that ends the span. A board with no (stackup) block has KiCad's default
#     one, made from its thickness (`kicad_parser.length_stackup`).
#     Every release: a board whose Board Setup does not "use stackup height
#     for length calculations" (`rules.use_height_for_length_calcs` off)
#     charges no via anything (#1731, `via_height_in_length`).
#
# Items are taken in board-file order; KiCad takes them in memory order, which
# matters only where a joint could merge either way. Not modelled: true arc
# length (an arc is measured on the parser's chords, within a few um), and
# oval, custom and tilted pad outlines (the exact outline is used).
_NM_PER_MM = 1_000_000


def _nm(v: float) -> int:
    """mm -> integer nanometres, rounded half away from zero (KiROUND)."""
    return int(math.floor(v * _NM_PER_MM + 0.5)) if v >= 0 \
        else -int(math.floor(-v * _NM_PER_MM + 0.5))


def _kiround(v: float) -> int:
    return int(math.floor(v + 0.5)) if v >= 0 else -int(math.floor(-v + 0.5))


def _cdiv(a: int, b: int) -> int:
    """C integer division (truncates toward zero)."""
    q = abs(a) // abs(b)
    return q if (a < 0) == (b < 0) else -q


def _rescale(num: int, value: int, den: int) -> int:
    """KiCad's int64 rescale: num * value / den, rounded to nearest."""
    prod = num * value
    half = _cdiv(den, 2)
    if (prod < 0) != (den < 0):
        return _cdiv(prod - half, den)
    return _cdiv(prod + half, den)


def _vec_norm(dx: int, dy: int) -> int:
    """VECTOR2<integer>::EuclideanNorm."""
    ax, ay = abs(dx), abs(dy)
    if ax == ay:
        return _kiround(ax * math.sqrt(2.0))
    if dx == 0:
        return ay
    if dy == 0:
        return ax
    return _kiround(math.hypot(dx, dy))


def _seg_len(p, q) -> int:
    """SEG::Length: one track piece, rounded to a nanometre."""
    return _vec_norm(p[0] - q[0], p[1] - q[1])


def _chain_len(pts) -> int:
    return sum(_seg_len(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


def _resize(dx: int, dy: int, new_len: int):
    """VECTOR2I::Resize."""
    if dx == 0 and dy == 0:
        return 0, 0
    if abs(dx) == abs(dy):
        nx = ny = abs(new_len) * math.sqrt(0.5)
    else:
        x_sq, y_sq = dx * dx, dy * dy
        l_sq = x_sq + y_sq
        n_sq = new_len * new_len
        nx = math.sqrt(_rescale(n_sq, x_sq, l_sq))
        ny = math.sqrt(_rescale(n_sq, y_sq, l_sq))
    sg = (new_len > 0) - (new_len < 0)
    return ((-_kiround(nx) if dx < 0 else _kiround(nx)) * sg,
            (-_kiround(ny) if dy < 0 else _kiround(ny)) * sg)


def _seg_sq_dist(a, b, p) -> int:
    """SEG::SquaredDistance(point)."""
    abx, aby = b[0] - a[0], b[1] - a[1]
    apx, apy = p[0] - a[0], p[1] - a[1]
    e = apx * abx + apy * aby
    if e <= 0:
        return apx * apx + apy * apy
    f = abx * abx + aby * aby
    if e >= f:
        bpx, bpy = p[0] - b[0], p[1] - b[1]
        return bpx * bpx + bpy * bpy
    g = (apx * apx + apy * apy) - (float(e) * e) / f
    return 0 if g < 0 else _kiround(g)


def _circle_seg_intersections(cx: int, cy: int, r: int, a, b):
    """CIRCLE::Intersect(SEG): the line's crossings that lie on the segment."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    l2 = dx * dx + dy * dy
    if l2 == 0:
        return []
    t = dx * (cx - a[0]) + dy * (cy - a[1])
    m = (a[0] + _rescale(t, dx, l2), a[1] + _rescale(t, dy, l2))
    om = _vec_norm(m[0] - cx, m[1] - cy)
    if om > r + 4:
        return []
    if om >= r - 4:
        pts = [m]
    else:
        half = int(math.sqrt(r * r - om * om))
        vx, vy = _resize(dx, dy, half)
        pts = [(vx + m[0], vy + m[1]), (-vx + m[0], -vy + m[1])]
    return [q for q in pts if _seg_sq_dist(a, b, q) <= 3]


def _disc_holds(cx: int, cy: int, r: int, p) -> bool:
    """SHAPE_CIRCLE::Collide(point, 0)."""
    d2 = (p[0] - cx) ** 2 + (p[1] - cy) ** 2
    return d2 == 0 or d2 < r * r


def _clip_run_to_via(pts, cx: int, cy: int, r: int, forward: bool):
    """LENGTH_DELAY_CALCULATION::clipLineToVia: cut a run that starts (or, not
    forward, ends) inside a via pad at the pad edge and measure it to the via
    centre. Returns the new point list (the same one when nothing is outside)."""
    n = len(pts)
    start = 0 if forward else n - 1
    delta = 1 if forward else -1
    v = start + delta
    while 0 <= v < n:
        if not _disc_holds(cx, cy, r, pts[v]):
            hits = _circle_seg_intersections(cx, cy, r, pts[v], pts[v - delta])
            best = None
            for q in hits:
                if best is None or ((q[0] - pts[v][0]) ** 2 + (q[1] - pts[v][1]) ** 2
                                    < (best[0] - pts[v][0]) ** 2 + (best[1] - pts[v][1]) ** 2):
                    best = q
            mid = [best] if best is not None else []
            if forward:
                return [(cx, cy)] + mid + pts[v:]
            return pts[:v + 1] + mid + [(cx, cy)]
        v += delta
    return pts


_KI_MAX_ERROR_NM = 5000            # ARC_HIGH_DEF, the board's default max error


def _ki_rotate(x: int, y: int, deg: float):
    """RotatePoint(VECTOR2I&, EDA_ANGLE), with EDA_ANGLE's exact sin and cos at
    multiples of 45 degrees."""
    a = deg % 360.0
    if a == 0.0:
        return x, y
    if a == 90.0:
        return y, -x
    if a == 180.0:
        return -x, -y
    if a == 270.0:
        return -y, x
    r2 = math.sqrt(0.5)
    sn = {45.0: r2, 135.0: r2, 225.0: -r2, 315.0: -r2}.get(a)
    cs = {45.0: r2, 315.0: r2, 135.0: -r2, 225.0: -r2}.get(a)
    if sn is None:
        sn, cs = math.sin(a * math.pi / 180.0), math.cos(a * math.pi / 180.0)
    return _kiround(y * sn + x * cs), _kiround(y * cs - x * sn)


def _circle_ring(cx: int, cy: int, radius: int):
    """TransformCircleToPolygon(..., ERROR_INSIDE, min 16 segments): the pad
    outline KiCad tests a track against (the vertices sit on the circle)."""
    from kicad_parser import _ki_arc_to_segment_count
    n = max(16, _ki_arc_to_segment_count(radius, _KI_MAX_ERROR_NM, 360.0))
    n = (n + 7) // 8 * 8
    delta = 360.0 / n
    ring = []
    k = 0
    while True:
        ang = delta / 2 + k * delta
        if ang >= 360.0:
            break
        dx, dy = _ki_rotate(radius, 0, ang)
        ring.append((cx + dx, cy + dy))
        k += 1
    return ring


def _roundrect_ring(cx: int, cy: int, w: int, h: int, radius: int):
    """TransformRoundChamferedRectToPolygon(..., ERROR_INSIDE) for a pad whose
    axes are the board's: corner arcs are polylines of at least 16 segments per
    turn, the first and last segment of an arc equal."""
    from kicad_parser import _ki_arc_to_segment_count
    sx, sy = w // 2, h // 2
    corners = [(-sx, -sy), (sx, -sy), (sx, sy), (-sx, sy)]
    if radius <= 0:
        return [(cx + x, cy + y) for x, y in corners]
    ring = []
    incoming = (corners[0][0] - corners[-1][0], corners[0][1] - corners[-1][1])
    for n, cur in enumerate(corners):
        nxt = corners[(n + 1) % 4]
        outgoing = (nxt[0] - cur[0], nxt[1] - cur[1])
        # every corner of a rectangle turns 90 degrees
        num_segs = max(16, _ki_arc_to_segment_count(radius, _KI_MAX_ERROR_NM, 360.0))
        ang_delta = 360.0 / num_segs
        last_seg = 90.0
        while last_seg > ang_delta:
            last_seg -= ang_delta
        ang_pos = ang_delta if last_seg == 0 else (ang_delta + last_seg) / 2
        d = radius                                   # tan(45) = 1: transition = radius
        ilen = _vec_norm(*incoming)
        ux, uy = incoming[0] / ilen, incoming[1] / ilen
        arc_start = (cur[0] - _kiround(ux * d), cur[1] - _kiround(uy * d))
        perp = (-incoming[1], incoming[0])
        plen = _vec_norm(*perp)
        center = (arc_start[0] + _kiround(perp[0] / plen * radius),
                  arc_start[1] + _kiround(perp[1] / plen * radius))
        origin = (arc_start[0] - center[0], arc_start[1] - center[1])
        ring.append((cx + arc_start[0], cy + arc_start[1]))
        end_angle = 90.0
        while ang_pos < end_angle:
            rx, ry = _ki_rotate(origin[0], origin[1], -ang_pos)
            ring.append((cx + center[0] + rx, cy + center[1] + ry))
            ang_pos += ang_delta
        # the arc ends where the outgoing edge begins: the corner reflected
        # through the arc centre line, i.e. start point + 2*(projection)
        ring.append((cx + cur[0] + _kiround(outgoing[0] / _vec_norm(*outgoing) * d),
                     cy + cur[1] + _kiround(outgoing[1] / _vec_norm(*outgoing) * d)))
        incoming = outgoing
    return ring


def _pad_ring_nm(pad):
    """The outline polygon KiCad tests tracks against for this pad (the
    ERROR_INSIDE polygon), in nm, or None for a shape not modelled (oval,
    custom, tilted: tested on the exact outline instead)."""
    if getattr(pad, 'polygons', None) or getattr(pad, 'rect_rotation', 0.0):
        return None
    cx, cy = _nm(pad.global_x), _nm(pad.global_y)
    w, h = _nm(pad.size_x), _nm(pad.size_y)
    if pad.shape == 'circle':
        return _circle_ring(cx, cy, w // 2)
    if pad.shape == 'rect':
        return _roundrect_ring(cx, cy, w, h, 0)
    if pad.shape == 'roundrect':
        return _roundrect_ring(cx, cy, w, h, _kiround(min(w, h) * pad.roundrect_rratio))
    return None


def _ring_holds(ring, p) -> bool:
    """SHAPE_LINE_CHAIN_BASE::PointInside(p, 0), which SHAPE_POLY_SET::Contains
    asks: integer ray casting, with no tolerance at the outline."""
    x, y = p
    inside = False
    n = len(ring)
    for i in range(n):
        x1, y1 = ring[i]
        x2, y2 = ring[(i + 1) % n]
        if y2 == y1:
            continue
        if ((y1 >= y) != (y2 >= y)) and x - x1 < _rescale(x2 - x1, y - y1, y2 - y1):
            inside = not inside
    return inside


def _edge_cross(ea, eb, a, b):
    """SEG(ea, eb).NearestPoint(SEG(a, b)) when they cross: KiCad's integer
    intersection, taken along (a, b). None when they do not touch."""
    d1 = (eb[0] - ea[0], eb[1] - ea[1])
    d2 = (b[0] - a[0], b[1] - a[1])
    off = (a[0] - ea[0], a[1] - ea[1])
    det = d2[0] * d1[1] - d2[1] * d1[0]
    if det == 0:
        return None
    p2 = d2[0] * off[1] - d2[1] * off[0]
    p1 = d1[0] * off[1] - d1[1] * off[0]
    if det > 0:
        if p1 < 0 or p1 > det or p2 < 0 or p2 > det:
            return None
    elif p1 > 0 or p1 < det or p2 > 0 or p2 < det:
        return None
    return (a[0] + _rescale(p1, d2[0], det), a[1] + _rescale(p1, d2[1], det))


def _point_to_pad_distance():
    """check_drc.point_to_pad_distance (imported lazily: check_drc imports this
    module)."""
    from check_drc import point_to_pad_distance
    return point_to_pad_distance


def _pad_holds_nm(pad, p, ring=None) -> bool:
    """Is the nm point `p` inside the pad's outline?"""
    if ring is None:
        ring = _pad_ring_nm(pad)
    if ring:
        return _ring_holds(ring, p)
    return _point_to_pad_distance()(p[0] / _NM_PER_MM, p[1] / _NM_PER_MM, pad) <= 0.0


def _pad_edge_nm(pad, inside, outside, ring=None):
    """Where the straight track piece (outside -> inside) meets the pad outline,
    in nm: the first outline edge it crosses (SHAPE_POLY_SET::Collide's
    location), or -- for a pad outline not modelled -- found by bisection on
    the pad's distance function."""
    if ring:
        n = len(ring)
        for i in range(n):
            hit = _edge_cross(ring[i], ring[(i + 1) % n], outside, inside)
            if hit is not None:
                return hit
    lo, hi = 0.0, 1.0                    # fraction from `inside` toward `outside`
    for _ in range(50):
        mid = (lo + hi) / 2
        x = inside[0] + (outside[0] - inside[0]) * mid
        y = inside[1] + (outside[1] - inside[1]) * mid
        if _pad_holds_nm(pad, (x, y), ring):
            lo = mid
        else:
            hi = mid
    t = (lo + hi) / 2
    return (_kiround(inside[0] + (outside[0] - inside[0]) * t),
            _kiround(inside[1] + (outside[1] - inside[1]) * t))


def _clip_run_to_pad(pts, pad, pos, forward: bool):
    """LENGTH_DELAY_CALCULATION::clipLineToPad: a run that ends at a pad's
    anchor is cut where it leaves the pad outline and measured to the anchor."""
    ring = _pad_ring_nm(pad)
    n = len(pts)
    start = 0 if forward else n - 1
    delta = 1 if forward else -1
    v = start + delta
    while 0 <= v < n:
        if not _pad_holds_nm(pad, pts[v], ring):
            edge = _pad_edge_nm(pad, pts[v - delta], pts[v], ring)
            if forward:
                return [pos, edge] + pts[v:]
            return pts[:v + 1] + [edge, pos]
        v += delta
    return pts


class _Line:
    """One KiCad track item: a straight track, or an arc (which the parser
    hands over as consecutive chords sharing the arc's uuid), as a chain of
    nm points."""
    __slots__ = ('layer', 'pts', 'arc')

    def __init__(self, layer, pts, arc=False):
        self.layer, self.pts, self.arc = layer, pts, arc


def _line_items(segments) -> List[_Line]:
    items: List[_Line] = []
    prev_uuid = None
    for s in segments:
        a = (_nm(s.start_x), _nm(s.start_y))
        b = (_nm(s.end_x), _nm(s.end_y))
        last = items[-1] if items else None
        if (s.uuid and s.uuid == prev_uuid and last is not None
                and last.layer == s.layer and last.pts[-1] == a):
            last.pts.append(b)
            last.arc = True
        else:
            items.append(_Line(s.layer, [a, b]))
        prev_uuid = s.uuid
    return items


def _join_chains(pts, other, at_start: bool):
    """mergeShapeLineChains: `other` joined onto `pts` at its start or end."""
    if at_start:
        if other[0] == pts[0]:
            return other[::-1] + pts[1:]
        return other[:-1] + pts
    if other[0] == pts[-1]:
        return pts + other[1:]
    return pts + other[::-1][1:]


def _merge_runs(items: List[_Line], key) -> List[_Line]:
    """LENGTH_DELAY_CALCULATION::mergeLines as release `key` does it: the runs
    that stay in use."""
    at: Dict[Tuple[int, int], List[int]] = {}
    for i, it in enumerate(items):
        at.setdefault(it.pts[0], []).append(i)
        if it.pts[-1] != it.pts[0]:
            at.setdefault(it.pts[-1], []).append(i)
    static = key >= (10, 0, 7)      # 9198857b: the map is no longer pruned
    arcs_merge = key >= (10, 0, 5)  # 656bb88e

    def drop(j):
        for p in {items[j].pts[0], items[j].pts[-1]}:
            at[p].remove(j)

    merged = [False] * len(items)
    runs = []
    for i, it in enumerate(items):
        if merged[i]:
            continue
        merged[i] = True
        if not static:
            drop(i)
        pts = list(it.pts)
        while True:
            joined = False
            for at_start, pos in ((True, pts[0]), (False, pts[-1])):
                bucket = at.get(pos, ())
                if static:
                    same = [j for j in bucket if items[j].layer == it.layer]
                    cand = [j for j in same if j != i and not merged[j]]
                    if len(same) != 2 or not cand:
                        continue
                    j = cand[-1]
                else:
                    if len(bucket) != 1:
                        continue
                    j = bucket[0]
                    if (items[j].arc and not arcs_merge) \
                            or items[j].layer != it.layer:
                        continue
                merged[j] = True
                pts = _join_chains(pts, items[j].pts, at_start)
                if not static:
                    drop(j)
                joined = True
            if not joined:
                break
        runs.append(_Line(it.layer, pts, it.arc))
    return runs


def _stackup_height_nm(pcb_data, first: str, second: str, half_inner: bool) -> int:
    """BOARD_STACKUP::GetLayerDistance: the stackup from `first` to `second`
    inclusive -- with half of each INNER copper layer that ends the span when
    `half_inner` (KiCad 10.0.2, 848f6dcd). A board that declares no stackup
    is measured through KiCad's default one (`length_stackup`). 0 when the
    layers are equal or not in it."""
    stackup = length_stackup(pcb_data.board_info)
    if not stackup or first == second:
        return 0
    idx = {}
    for i, layer in enumerate(stackup):
        idx.setdefault(layer.name, i)
    if first not in idx or second not in idx:
        return 0
    lo, hi = sorted((idx[first], idx[second]))
    total = 0
    for i in range(lo, hi + 1):
        layer = stackup[i]
        t = _nm(layer.thickness)
        if (half_inner and i in (lo, hi) and layer.name.endswith('.Cu')
                and layer.name not in ('F.Cu', 'B.Cu')):
            t //= 2
        total += t
    return total


def _copper_stack(pcb_data):
    copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    if not copper:
        copper = [l.name for l in (getattr(pcb_data.board_info, 'stackup', None) or [])
                  if l.name.endswith('.Cu')]
    return copper


def _pad_anchor_nm(pad):
    """PAD::GetPosition, in nm: the drill position of a pad whose copper is
    offset from it, else the pad centre."""
    hx = getattr(pad, 'hole_x', None)
    hy = getattr(pad, 'hole_y', None)
    if hx is not None and hy is not None:
        return _nm(hx), _nm(hy)
    return _nm(pad.global_x), _nm(pad.global_y)


def _via_pad_side(via, pads, pcb_data, copper):
    """10.0.5: the side layer of the first pad KiCad's connectivity finds
    connected to `via` (a same-net pad whose copper overlaps the via pad on a
    shared layer), or None -- an SMD or connector pad's first copper layer, a
    through-hole pad's footprint side."""
    from geometry_utils import via_copper_layers
    on = set(via_copper_layers(via, copper))
    r = via.size / 2
    for p in pads:
        if p.pad_type == 'np_thru_hole':
            continue
        if not getattr(p, 'polygons', None) \
                and abs(p.global_x - via.x) > r + p.size_x + p.size_y:
            continue
        layers = expand_pad_layers(p.layers, copper)
        if not set(layers) & on:
            continue
        if _point_to_pad_distance()(via.x, via.y, p) >= r:
            continue
        if p.pad_type in ('smd', 'connect'):
            mine = [l for l in copper if l in set(layers)]
            return mine[0] if mine else None
        fp = (getattr(pcb_data, 'footprints', None) or {}).get(p.component_ref)
        side = getattr(fp, 'layer', None)
        return side if side in copper else (copper[0] if copper else None)
    return None


def _touched_via_layers(via, c, r, segments, copper):
    """10.0.0 to 10.0.3, a via no track ends at: the via layers on which a
    same-net track's copper touches the via pad (CalculateViaLayers, from
    KiCad's connectivity), in stack order."""
    from geometry_utils import via_copper_layers
    on = via_copper_layers(via, copper) if copper else list(via.layers or ())
    hit = set()
    for s in segments:
        if s.layer in hit or s.layer not in on:
            continue
        reach = r + _nm(s.width) // 2
        a = (_nm(s.start_x), _nm(s.start_y))
        b = (_nm(s.end_x), _nm(s.end_y))
        d2 = _seg_sq_dist(a, b, c)
        if d2 == 0 or d2 < reach * reach:
            hit.add(s.layer)
    return [l for l in on if l in hit]


def _via_charges_nm(pcb_data, vias, items: List[_Line], segments, pads,
                    key, spans: Optional[list] = None) -> List[int]:
    """The barrel KiCad charges each of `vias`, in nm, as release `key` does
    (step 1 and 5 of the block comment above). `spans`, when given, is
    filled with one entry per via: the (upper, lower) copper layers the
    charge was measured between, or None for a via charged nothing."""
    from geometry_utils import via_end_layers
    if not via_height_in_length(pcb_data):
        if spans is not None:
            spans.extend([None] * len(vias))
        return [0] * len(vias)       # #1731: Board Setup counts no via height
    copper = _copper_stack(pcb_data)
    rank = {l: i for i, l in enumerate(copper)}
    half = key >= (10, 0, 2)
    off_centre = key >= (10, 0, 4)       # 19cc51bd
    pad_side = key >= (10, 0, 5)         # e4f5c357

    _last = [None]

    def height(layers):
        span = sorted({l for l in layers if l in rank}, key=rank.get)
        if len(span) < 2:
            _last[0] = None
            return 0
        _last[0] = (span[0], span[-1])
        return _stackup_height_nm(pcb_data, span[0], span[-1], half)

    ends: Dict[Tuple[int, int], List[int]] = {}
    for i, it in enumerate(items):
        ends.setdefault(it.pts[0], []).append(i)
        if it.pts[-1] != it.pts[0]:
            ends.setdefault(it.pts[-1], []).append(i)
    # Track ends bucketed by a grid of the widest via pad, so a net with
    # thousands of vias and tracks is not searched via x track.
    cell = max([_nm(v.size) // 2 for v in vias] + [1])
    grid: Dict[Tuple[int, int], List[Tuple[int, int]]] = {}
    if off_centre:
        for p in ends:
            grid.setdefault((p[0] // cell, p[1] // cell), []).append(p)
    out = []
    for v in vias:
        _last[0] = None
        c = (_nm(v.x), _nm(v.y))
        r = _nm(v.size) // 2
        joined = set(ends.get(c, ()))
        if off_centre:
            gx, gy = c[0] // cell, c[1] // cell
            for ix in (gx - 1, gx, gx + 1):
                for iy in (gy - 1, gy, gy + 1):
                    for p in grid.get((ix, iy), ()):
                        if p != c and _disc_holds(c[0], c[1], r, p):
                            joined.update(ends[p])
        elif not joined:
            # No track ends at the centre: the via keeps the span its own
            # connectivity gave it.
            touched = _touched_via_layers(v, c, r, segments, copper)
            top, bottom = via_end_layers(v)
            if len(touched) >= 2:
                top, bottom = touched[0], touched[-1]
            elif touched:
                top = touched[0]
            out.append(height((top, bottom)))
            if spans is not None:
                spans.append(_last[0])
            continue
        layers = {items[i].layer for i in joined}
        if pad_side:
            side = _via_pad_side(v, pads, pcb_data, copper)
            if side:
                layers.add(side)
            out.append(height(layers))
        elif len(joined) == 1:
            line_layer = next(iter(layers))
            anchored = [p for p in pads if _pad_anchor_nm(p) == c]
            pad_layers = (expand_pad_layers(anchored[0].layers, copper)
                          if len(anchored) == 1 else ())
            if pad_layers and line_layer not in pad_layers:
                first = [l for l in copper if l in set(pad_layers)][0]
                out.append(height((line_layer, first)))
            else:
                out.append(0)
        else:
            out.append(height(layers))
        if spans is not None:
            spans.append(_last[0])
    return out


def _clip_runs_at_vias(runs: List[_Line], vias) -> None:
    """10.0.4 OptimiseTraceInVia: a run whose first (else last) point lies in a
    via pad is cut at the pad edge and measured to the via centre."""
    if not vias:
        return
    vinfo = [(_nm(v.x), _nm(v.y), _nm(v.size) // 2) for v in vias]
    cell = max(max(r for _, _, r in vinfo), 1)
    vgrid: Dict[Tuple[int, int], List[int]] = {}
    for k, (cx, cy, _r) in enumerate(vinfo):
        vgrid.setdefault((cx // cell, cy // cell), []).append(k)

    def near(p):
        # a run end moves at most one via radius per cut, so two cells out
        # reach every via a cut end can land in
        gx, gy = p[0] // cell, p[1] // cell
        return {k for ix in range(gx - 2, gx + 3) for iy in range(gy - 2, gy + 3)
                for k in vgrid.get((ix, iy), ())}

    for run in runs:
        pts = run.pts
        for k in sorted(near(pts[0]) | near(pts[-1])):
            cx, cy, r = vinfo[k]
            if _disc_holds(cx, cy, r, pts[0]):
                pts = _clip_run_to_via(pts, cx, cy, r, True)
            elif _disc_holds(cx, cy, r, pts[-1]):
                pts = _clip_run_to_via(pts, cx, cy, r, False)
        run.pts = pts


def _clip_runs_in_pads(runs: List[_Line], pads, copper) -> None:
    """OptimiseTracesInPads: a run with an end at a pad's anchor, on a layer
    the pad has copper on, is cut from whichever end the pad holds (the start
    first)."""
    ends: Dict[Tuple[int, int], List[int]] = {}
    for k, run in enumerate(runs):
        ends.setdefault(run.pts[0], []).append(k)
        if run.pts[-1] != run.pts[0]:
            ends.setdefault(run.pts[-1], []).append(k)
    for pad in pads:
        if pad.pad_type == 'np_thru_hole':
            continue
        pos = _pad_anchor_nm(pad)
        if pos not in ends:
            continue
        layers = set(expand_pad_layers(pad.layers, copper))
        ring = _pad_ring_nm(pad)
        for k in ends[pos]:
            run = runs[k]
            if run.layer not in layers:
                continue
            if _pad_holds_nm(pad, run.pts[0], ring):
                run.pts = _clip_run_to_pad(run.pts, pad, pos, True)
            elif _pad_holds_nm(pad, run.pts[-1], ring):
                run.pts = _clip_run_to_pad(run.pts, pad, pos, False)


def _tracks(segments):
    """The net's track copper: graphic copper is not a track to KiCad's
    length DRC."""
    return [s for s in segments if not getattr(s, 'graphic', False)]


def kicad_net_length_nm(pcb_data, segments, vias, pads,
                        release: Optional[str] = None) -> int:
    """Track plus via length of ONE net, in integer nm, as the length DRC of
    KiCad `release` (default `length_measure_release()`) measures it (#1313,
    #1432): see the block comment above. `segments`, `vias` and `pads` are
    the net's. Pad-to-die is added by the caller."""
    by_layer, via_nm = kicad_net_length_parts_nm(pcb_data, segments, vias, pads, release)
    return sum(by_layer.values()) + via_nm


def kicad_net_length_parts_nm(pcb_data, segments, vias, pads,
                              release: Optional[str] = None
                              ) -> Tuple[Dict[str, int], int]:
    """`kicad_net_length_nm` in its parts (#1846): ({copper layer: track nm},
    via barrel nm). What a time-domain delay is summed from -- each layer's
    track length and the via length carry their own delay."""
    key = _release_key(length_measure_release(release))
    copper = _copper_stack(pcb_data)
    segments = _tracks(segments)
    items = _line_items(segments)
    via_nm = sum(_via_charges_nm(pcb_data, vias, items, segments, pads, key))
    runs = _merge_runs(items, key)
    if key >= (10, 0, 4):
        _clip_runs_at_vias(runs, vias)
    _clip_runs_in_pads(runs, pads, copper)
    by_layer: Dict[str, int] = {}
    for run in runs:
        by_layer[run.layer] = by_layer.get(run.layer, 0) + _chain_len(run.pts)
    return by_layer, via_nm


def kicad_net_via_parts_nm(pcb_data, segments, vias, pads,
                           release: Optional[str] = None) -> List[Tuple[int, Optional[tuple]]]:
    """Per via of `vias`, in their order: (the barrel nm KiCad charges it,
    the (upper, lower) copper layers the signal joins it on, or None). What a
    tuning profile's via override is looked up by: KiCad keys it on the
    signal's two layers and the via's own two."""
    key = _release_key(length_measure_release(release))
    segments = _tracks(segments)
    spans: list = []
    nm = _via_charges_nm(pcb_data, vias, _line_items(segments), segments, pads, key, spans)
    return list(zip(nm, spans))


def kicad_via_length(via: Via, segments, pads, pcb_data,
                     release: Optional[str] = None) -> float:
    """The barrel length KiCad's length DRC charges one via, in mm (#1313,
    #1432), as KiCad `release` (default `length_measure_release()`) charges
    it: the stackup between the outermost and innermost copper layers the via
    joins (see the block comment above). One joined layer, or none, charges
    nothing. `segments` and `pads` are the via's net's."""
    key = _release_key(length_measure_release(release))
    segments = _tracks(segments)
    return _via_charges_nm(pcb_data, [via], _line_items(segments), segments,
                           pads, key)[0] / _NM_PER_MM


def net_copper_lengths(pcb_data: PCBData, net_ids=None,
                       include_vias: bool = True,
                       release: Optional[str] = None) -> Dict[int, float]:
    """{net_id: total copper length mm} in ONE pass over the board's copper.

    Same measurement as `net_copper_length`, but for many nets at once -- a
    length-match group audit would otherwise rescan every segment per net.
    net_ids=None covers every net that has copper.
    """
    wanted = set(net_ids) if net_ids is not None else None
    segs_by: Dict[int, List[Segment]] = {}
    vias_by: Dict[int, List[Via]] = {}
    for s in pcb_data.segments:
        if wanted is None or s.net_id in wanted:
            segs_by.setdefault(s.net_id, []).append(s)
    if include_vias:
        for v in pcb_data.vias:
            if wanted is None or v.net_id in wanted:
                vias_by.setdefault(v.net_id, []).append(v)
    out = {}
    pads_by = getattr(pcb_data, 'pads_by_net', None) or {}
    for nid in (wanted if wanted is not None else set(segs_by) | set(vias_by)):
        segs = segs_by.get(nid, [])
        if not include_vias:
            out[nid] = math.fsum(segment_length(s) for s in segs)
        else:
            out[nid] = kicad_net_length_nm(pcb_data, segs, vias_by.get(nid, []),
                                           pads_by.get(nid) or [],
                                           release) / _NM_PER_MM
    return out


def _pad_holds_point(pad: Pad, x: float, y: float, tol: float = 0.02) -> bool:
    """Is (x, y) inside the pad's copper (bbox test + tolerance)?"""
    hx = pad.size_x / 2 + tol
    hy = pad.size_y / 2 + tol
    return abs(x - pad.global_x) <= hx and abs(y - pad.global_y) <= hy


def pin_pair_path_length(pcb_data: PCBData, net_id: int,
                         pad_a: Pad, pad_b: Pad,
                         tolerance: float = 0.02) -> Optional[float]:
    """Shortest copper path length between TWO PADS of one net, in mm (#489 §7).

    The pin-pair ("from-to") measurement length matching actually needs, and
    what `net_copper_length` cannot give: on a multipoint net -- a fly-by DDR
    address bus, a daisy-chained clock, anything with a stub -- total net copper
    is the sum of every branch and matches no signal path at all.

    Walks a WEIGHTED graph over the net's own copper: each segment contributes
    an edge of its own length, coincident endpoints and T-junctions (an endpoint
    landing on another segment's interior) join at zero cost, and a via joins
    the layers it spans at its barrel length from the stackup, a track reaching
    it straight from where it enters the via's copper to the centre (#1583);
    a via's layer steps are charged the stackup between them (#1623). Pads
    attach to any endpoint or T-point whose track copper touches theirs, a
    via whose copper overlaps theirs, and each other where their copper
    touches (#1629).

    When no track path joins the two pads, the net's other copper pads are
    attached too (#1867), so a path that runs THROUGH one -- a lane that
    enters an in-line part's pad at one point and leaves it at another, with
    no track between the two -- is walked. Such a pad is charged in its
    plane the way a via is (#1583): a track is measured up to where its
    centreline crosses the pad's copper outline, and the walk is charged the
    straight line from there to the pad's centre, then from the centre
    straight to where it leaves (the outline crossing of the track it leaves
    on). The track inside the pad is not counted on top of that hop. Where
    no track crosses the outline the hop starts at the copper the walk does
    meet: a track end inside the pad or whose round end touches it, the
    centre of a via whose copper overlaps it, or -- for two passed pads whose
    copper touches -- the other pad's centre. Changing layer in a drilled
    pad's barrel costs nothing, as in an end pad. The two end pads, and a
    pad whose copper touches one of them (#1629: one terminal with it, such
    as a module's overlapping twin of that pad), are joined free where a
    run of track ENDS in or on them -- a track end, or a branch point where
    three or more pieces meet -- the run measured as drawn, as KiCad
    measures a run to its end. A node where a run only goes on (two pieces:
    a joint or a bend) is charged its straight distance to the pad's
    centre, and a run is cut where it crosses their outline: the hop KiCad
    measures for a run that ends at the pad's anchor (#2224). So where a
    run's segments are split does not change its length; a joint on an end
    pad's edge or inside it used to be joined free, and one straight lane
    read 10, 9 or 8 mm. A
    length the track copper alone gives is returned as it was: the other
    pads are not attached then, so a pad's centre is never a short cut for
    it.

    Returns None when the two pads are not joined by copper (an unrouted or
    broken net) -- distinguish that from 0.0, which means pad-to-pad direct
    contact. Zone/pour connections are NOT traversed: a net that reaches its
    pads only through a plane has no track path and returns None.
    """
    length = _pin_pair_walk(pcb_data, net_id, pad_a, pad_b, (), tolerance)
    if length is not None:
        return length
    passed = [p for p in _copper_pads(pcb_data, net_id)
              if p is not pad_a and p is not pad_b]
    if not passed:
        return None
    return _pin_pair_walk(pcb_data, net_id, pad_a, pad_b, passed, tolerance)


def _pin_pair_walk(pcb_data: PCBData, net_id: int, pad_a: Pad, pad_b: Pad,
                   passed, tolerance: float) -> Optional[float]:
    """The shortest walk from `pad_a` to `pad_b` over `_net_track_graph`,
    with the pads in `passed` attached as pads a walk only passes; None when
    nothing joins the two."""
    graph = _net_track_graph(pcb_data, net_id, [pad_a, pad_b] + list(passed),
                             tolerance, through=frozenset(id(p) for p in passed),
                             charge_end_joints=True)
    if graph is None:
        return None
    adjacency, pad_nodes = graph
    starts = pad_nodes.get(id(pad_a)) or []
    goals = set(pad_nodes.get(id(pad_b)) or [])
    if not starts or not goals:
        return None

    import heapq
    dist = {n: 0.0 for n in starts}
    heap = [(0.0, i, n) for i, n in enumerate(starts)]
    heapq.heapify(heap)
    counter = len(starts)
    while heap:
        d, _, node = heapq.heappop(heap)
        if d > dist.get(node, float('inf')) + 1e-12:
            continue
        if node in goals:
            return d
        for nxt, w in adjacency.get(node, ()):
            nd = d + w
            if nd < dist.get(nxt, float('inf')) - 1e-12:
                dist[nxt] = nd
                heapq.heappush(heap, (nd, counter, nxt))
                counter += 1
    return None


def _walk_between(pcb_data: PCBData, net_id: int, pad_a: Pad, pad_b: Pad, tolerance: float):
    """(the graph's adjacency, its detail, the edges and the nodes of the walk `pin_pair_path_length` measures between two pads of the
    net, from `pad_b` back to `pad_a`); None where no copper joins them"""
    others = [p for p in _copper_pads(pcb_data, net_id)
              if p is not pad_a and p is not pad_b]
    for passed in ([], others) if others else ([],):
        detail: dict = {}
        graph = _net_track_graph(pcb_data, net_id, [pad_a, pad_b] + passed, tolerance,
                                 detail=detail, through=frozenset(id(p) for p in passed),
                                 charge_end_joints=True)
        nodes: list = []
        walk = _pad_pair_walk(graph[0], detail['edges'], graph[1], pad_a, pad_b, nodes) if graph else None
        if walk is not None:
            return graph[0], detail, walk, nodes
    return None


def tracks_between(pcb_data: PCBData, net_id: int, pad_a: Pad, pad_b: Pad,
                   tolerance: float = 0.02) -> List[Segment]:
    """The tracks of the net that lie on the way `pin_pair_path_length`
    measures between two of its pads, in file order: a track elsewhere on the
    net -- the stub to a termination, the way on to a third part -- makes that
    way no longer. [] where no copper joins the two."""
    got = _walk_between(pcb_data, net_id, pad_a, pad_b, tolerance)
    on = {id(info[1]) for info in got[2] if info and info[0] == 'track'} if got else ()
    return [s for s in pcb_data.segments if id(s) in on]


def way_between(pcb_data: PCBData, net_id: int, pad_a: Pad, pad_b: Pad,
                tolerance: float = 0.02) -> Optional[list]:
    """The way a signal takes from `pad_a` to `pad_b` of the net, piece by piece and in turn: [(the track, or None for a hop inside a
    via's or a pad's copper, x, y where the piece begins, x, y where it ends, its layer, mm)], for a step down or up a via's barrel
    (None, x, y, x, y, (layer it comes from, layer it goes to), mm). The mm sum to `pin_pair_path_length`. None where no copper joins
    the two."""
    got = _walk_between(pcb_data, net_id, pad_a, pad_b, tolerance)
    if got is None:
        return None
    adjacency, detail, walk, nodes = got
    xy, out = detail['node_xy'], []
    for info, u, v in zip(reversed(walk), reversed(nodes), reversed(nodes[:-1])):
        (x0, y0, la), (x1, y1, lb) = xy[u], xy[v]
        if info and info[0] == 'track':
            _k, s, t0, t1 = info
            whole = math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
            at = lambda t: (s.start_x + (s.end_x - s.start_x) * t / whole,                                     # noqa: E731
                            s.start_y + (s.end_y - s.start_y) * t / whole)
            p, q = at(t0), at(t1)
            if math.dist(p, (x0, y0)) + math.dist(q, (x1, y1)) > math.dist(q, (x0, y0)) + math.dist(p, (x1, y1)):
                p, q = q, p
            out.append((s, *p, *q, la, t1 - t0))
        else:
            mm = min(w for n, w in adjacency[u] if n == v)
            if mm:
                out.append((None, x0, y0, x1, y1, la if la == lb else (la, lb), mm))
    return out


def _copper_pads(pcb_data: PCBData, net_id: int) -> List[Pad]:
    """The net's pads that carry copper (`pad_has_copper`): an NPTH pad has
    none even when its layers list `*.Cu` (CLAUDE.md), and a paste-only pad is
    a window, not a pin -- no track can ever join either."""
    from kicad_parser import pad_has_copper
    return [p for p in (pcb_data.pads_by_net.get(net_id) or ())
            if pad_has_copper(p)]


def net_pads_joined(pcb_data: PCBData, net_id: int, pads=None,
                    tolerance: float = 0.02) -> bool:
    """Are ALL of the net's copper pads joined to each other by its TRACK copper? (#1246)

    The rule `pin_pair_path_length` applies to two pads, applied to every pad,
    on the same graph: segments, T-junctions and vias join, zones/pours do NOT.
    Copper joins where it touches, as check_connected and KiCad have it
    (#1629): a track whose round end reaches a pad's exact outline (a
    rotated pad, a cap that stops short of the edge), a via whose barrel
    overlaps a pad, two same-net pads whose copper overlaps, two same-layer
    tracks that cross mid-span (#1705). Before, it read a point inside the
    pad's axis box only, and an X crossing not at all, and check_drc and
    board_score skipped the skew of connected pairs KiCad graded out of range.
    False for an unrouted net, a net carrying only fanout stubs, a broken net,
    one whose pads meet only through a plane, and a net with fewer than two
    copper pads. `pads` overrides which pads must be joined (default: every
    copper pad of the net, NPTH and paste-only pads excluded).

    This is what makes a total-copper length MEAN something: total copper on a
    net whose pads are not joined is a stub length, or 0.0 with no copper at
    all, and neither is the length of anything.
    """
    pads = list(_copper_pads(pcb_data, net_id) if pads is None else pads)
    if len(pads) < 2:
        return False
    graph = _net_track_graph(pcb_data, net_id, pads, tolerance)
    if graph is None:
        return False
    adjacency, pad_nodes = graph
    seen = set(pad_nodes.get(id(pads[0])) or ())
    todo = list(seen)
    while todo:
        node = todo.pop()
        for nxt, _w in adjacency.get(node, ()):
            if nxt not in seen:
                seen.add(nxt)
                todo.append(nxt)
    return all(seen.intersection(pad_nodes.get(id(p)) or ()) for p in pads[1:])


def pad_to_die_length(pads) -> float:
    """Sum of the pads' pad-to-die lengths in mm (`Pad.die_length`, #1248)."""
    return math.fsum(getattr(p, 'die_length', 0.0) or 0.0 for p in (pads or ()))


def pad_to_die_delay(pads) -> float:
    """Sum of the pads' pad-to-die delays in ps (`Pad.die_delay`, #1248)."""
    return math.fsum(getattr(p, 'die_delay', 0.0) or 0.0 for p in (pads or ()))


def net_pad_to_die_length(pcb_data: PCBData, net_id: int) -> float:
    """The pad-to-die length KiCad's length/skew DRC adds to a net: EVERY pad of
    the net (#1248). KiCad 10's DRC sums `GetPadToDieLength()` over each pad in
    the rule's item set, next to the net's total track and via length
    (drc_test_provider_matched_length -> LENGTH_DELAY_CALCULATION::
    CalculateLengthDetails); its tuners add only the tuned path's START and END
    pads, which is the same set on a 2-pad net."""
    return pad_to_die_length((getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id))


def net_pad_to_die_delay(pcb_data: PCBData, net_id: int) -> float:
    """The time twin of `net_pad_to_die_length`, in ps: KiCad 10 adds each
    pad's `GetPadToDieDelay()` in the delay domain (it never converts a
    die_length into a delay)."""
    return pad_to_die_delay((getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id))


def pad_label(pad: Pad) -> str:
    """A pad as a grade names it: `REF.PAD`."""
    return f'{pad.component_ref}.{pad.pad_number}'


def _pad_order(pad: Pad):
    """A pad's place in the order `pin_pair_pads` breaks ties in: its
    `REF.PAD` label in natural order (U1.9 before U1.10), then (for two pads
    one label names) its position and layers -- never the order of the
    board file."""
    import re
    label = pad_label(pad)
    natural = [int(c) if c.isdigit() else c for c in re.split(r'(\d+)', label)]
    return (natural, label, pad.global_x, pad.global_y, tuple(pad.layers or ()))


def pin_pair_pads(pcb_data: PCBData, net_id: int, pads=None,
                  tolerance: float = 0.02, detail: Optional[dict] = None):
    """The two pads `mode='pin_pair'` measures a net between (#1866).

    `pads` names them: two of the net's copper pads, each a Pad or its
    `REF.PAD` label. Without it they are chosen from the net's COPPER pads
    (`_copper_pads`: an NPTH hole or a paste-only pad is no end of a lane),
    whatever order the board file lists its footprints in:
      - two copper pads: those two;
      - three or more, all joined by track copper (`net_pads_joined`): the
        two farthest apart ALONG the copper, by `pin_pair_path_length` over
        every pair -- the ends of the lane, where the walk between any other
        two is shorter;
      - three or more, not all joined: the two whose centres are farthest
        apart in a straight line. A copper length is not defined for a pad
        no track reaches, and the farthest of the pairs that are joined
        would grade a part of a broken lane as the whole of it; the
        straight line names the pair the routed lane will have to join,
        and its length reads None while that pair is apart.
    Ties (lengths equal to the nanometre) go to the pair whose labels come
    first in natural order (`_pad_order`: U1.9 before U1.10), and the pair
    is returned in that order.

    `detail`, when given, is filled with 'how' ('named', 'two_pads',
    'farthest_along_copper' or 'farthest_straight_line') and 'ambiguous':
    True when the pair was chosen from three or more copper pads, so a
    grade can say that the net's lane ends were assumed, not stated
    (board_score's `ambiguous_pair`).

    -> (pad_a, pad_b), or None when the net has fewer than two copper pads.
    Raises ValueError, with the reason, when `pads` is not two different
    copper pads of the net, each named once."""
    if detail is None:
        detail = {}
    detail.update(how='named', ambiguous=False)
    if pads is None:
        own = sorted(_copper_pads(pcb_data, net_id), key=_pad_order)
        if len(own) < 2:
            return None
        if len(own) == 2:
            detail['how'] = 'two_pads'
            return own[0], own[1]
        from itertools import combinations
        pairs = list(combinations(own, 2))     # in label order: ties go first
        detail['ambiguous'] = True
        if net_pads_joined(pcb_data, net_id, tolerance=tolerance):
            detail['how'] = 'farthest_along_copper'
            lengths = [pin_pair_path_length(pcb_data, net_id, a, b,
                                            tolerance=tolerance)
                       for a, b in pairs]
            if all(L is not None for L in lengths):
                best = max(range(len(pairs)), key=lambda i: round(lengths[i], 6))
                return pairs[best]
        detail['how'] = 'farthest_straight_line'
        best = max(range(len(pairs)), key=lambda i: round(math.hypot(
            pairs[i][0].global_x - pairs[i][1].global_x,
            pairs[i][0].global_y - pairs[i][1].global_y), 6))
        return pairs[best]
    name = getattr(pcb_data.nets.get(net_id), 'name', None) or str(net_id)
    pads = list(pads)
    if len(pads) != 2:
        raise ValueError(f'net {name}: {len(pads)} pad(s) given, a pin pair is two')
    own = _copper_pads(pcb_data, net_id)
    out = []
    for want in pads:
        if isinstance(want, str):
            hits = [p for p in own if pad_label(p) == want]
            if len(hits) != 1:
                raise ValueError(
                    f'net {name}: {want} names {len(hits)} of its copper pads '
                    f'({", ".join(sorted(pad_label(p) for p in own)) or "none"})')
            want = hits[0]
        elif not any(want is p for p in own):
            raise ValueError(f'net {name}: {pad_label(want)} is not one of its '
                             f'copper pads')
        out.append(want)
    if out[0] is out[1]:
        raise ValueError(f'net {name}: {pad_label(out[0])} is named twice')
    return out[0], out[1]


def net_match_length(pcb_data: PCBData, net_id: int, mode: str = 'total',
                     tolerance: float = 0.02,
                     include_pad_to_die: bool = True,
                     pads=None) -> Optional[float]:
    """The length a length-match group grades ONE net at, or None when it cannot be measured (#1246).

    One definition for every grader (`board_score --length-groups`, the
    review-routed-board recipe), so a verdict depends on the board and not on
    which mode or which tool asked:

      mode 'total'     total net copper (segments + via barrels, as
                       `net_copper_length`), but only when EVERY copper pad of
                       the net is joined by track copper (`net_pads_joined`),
                       plus every pad's pad-to-die length -- KiCad's
                       length/skew DRC.
      mode 'pin_pair'  the copper path between two pads of the net
                       (`pin_pair_path_length`) plus those two pads'
                       pad-to-die lengths -- KiCad's tuner, which adds its
                       start and end pads'. The two pads are `pads` (#1866,
                       `pin_pair_pads`: two Pads or `REF.PAD` labels; a
                       ValueError when they are not two copper pads of the
                       net), else the two copper pads `pin_pair_pads`
                       chooses: on a net of three or more, the two farthest
                       apart along the copper, whatever the file order.

    `include_pad_to_die=False` leaves the pad-to-die term out (copper only).
    Without it a board carrying `(die_length ...)` grades a spread KiCad does
    not see (#1248).

    None in both modes means "not routed yet" (unrouted, stub-only, broken, or
    pads joined only through a zone). It is never 0.0 and never a stub length:
    those are not the length of a signal, and grading them passed a copper-free
    group and failed a stub-only one.
    """
    if mode == 'pin_pair':
        pair = pin_pair_pads(pcb_data, net_id, pads, tolerance=tolerance)
        if pair is None:
            return None
        die = pad_to_die_length(pair) if include_pad_to_die else 0.0
        path = pin_pair_path_length(pcb_data, net_id, pair[0], pair[1],
                                    tolerance=tolerance)
        return None if path is None else path + die
    die = (net_match_pad_to_die(pcb_data, net_id, mode)
           if include_pad_to_die else 0.0)
    if not net_pads_joined(pcb_data, net_id, tolerance=tolerance):
        return None
    return net_copper_length(pcb_data, net_id) + die


def net_signal_length(pcb_data: PCBData, net_id: int,
                      tolerance: float = 0.02) -> Optional[float]:
    """The length of the copper a net's post-route cleanup will leave, read
    off the board BEFORE the cleanup has run (#1303), in mm with every pad's
    pad-to-die; None while its copper pads are not all joined.

    A route step's board still carries what its cleanup will trim: fanout
    stubs the new copper made dead ends, and loops where a leg and the
    coupled middle both join the same two points. So a 2-pad net reads its
    pad-to-pad copper path (the walk `pin_pair_path_length` takes), which is
    what a loop collapses to; a net with more pads reads its copper with every dead-end
    branch trimmed (leaves that are not pads, repeatedly). On imx6ulz DQS0
    this read P 21.31 / N 16.82 mm where the routing result said P 12.00 /
    N 13.08 (it carries no stub lengths after a seam re-ask) and the shipped
    board measured P 21.33 / N 16.82.

    The copper it keeps is then measured as KiCad's length/skew DRC measures
    it (#1623: `kicad_net_length_nm`, which `diff_pair_skew` and check_drc
    read for the shipped copper), so the matcher aims at the number KiCad
    grades: a run ending at a pad's anchor is charged from the pad's outline
    to the anchor, copper inside a pad that the run carries is charged, and a
    via the stackup between the layers its tracks leave on. The 2-pad path
    keeps, beside the copper it walks, the track pieces lying inside either
    pad, which the cleanup leaves. Reading the path's own walk instead (a
    track node inside a pad joined it at no cost) a pair KiCad read at
    0.014 mm read 1.11 mm here and shipped 1.10 mm after the matcher's
    meander. A track ending inside a via off its centre is given the
    straight line from where it enters the via's copper to the centre
    (#1583), the bridge the post-route cleanup lays there on a length-graded
    net (close_soft_joints): joined for free, a pair matched here to
    0.0006 mm shipped 0.76 mm of KiCad skew.

    A loop the 2-pad walk leaves out is charged when it meets the path at
    ONE node and runs along a segment the path uses (#1704,
    `_loops_off_one_node`): a track that runs past a corner and comes back
    along itself, which the cleanup cannot take out and KiCad charges. Left
    out, a pair KiCad read 2 mm apart read matched.

    What it still does not read is copper the cleanup will remove: a branch
    or a second way between two points the walk leaves out is not in it,
    which on copper that already shipped (no cleanup to come) KiCad does
    charge -- so shipped copper is measured with `net_match_length`."""
    pads = _copper_pads(pcb_data, net_id)
    if len(pads) < 2 or not net_pads_joined(pcb_data, net_id, pads, tolerance):
        return None
    die = net_pad_to_die_length(pcb_data, net_id)
    detail: dict = {}
    graph = _net_track_graph(pcb_data, net_id, pads, tolerance, detail=detail)
    if graph is None:
        return None
    adjacency, pad_nodes = graph
    infos = detail['edges']
    if len(pads) == 2:
        walk_nodes: List[int] = []
        picked = _pad_pair_walk(adjacency, infos, pad_nodes, pads[0], pads[1],
                                nodes=walk_nodes)
        if picked is None:
            return None
        # the track pieces lying inside either pad (both ends joined to its
        # hub on that layer): copper the run carries and KiCad charges
        joined = [set(detail['hub_joins'].get(h, ()))
                  for p in pads for h in pad_nodes.get(id(p)) or ()]
        for (u, v), lst in infos.items():
            if any(u in j and v in j for j in joined):
                picked.extend(info for _w, info in lst
                              if info and info[0] == 'track')
        picked.extend(_loops_off_one_node(infos, pad_nodes, walk_nodes, picked))
        return _selected_copper_mm(pcb_data, net_id, picked, detail) + die
    keep = {n for hubs in pad_nodes.values() for n in hubs}
    edges = [(u, v, info) for (u, v), lst in infos.items() for _w, info in lst]
    incident: Dict[int, List[int]] = {}
    for i, (u, v, _info) in enumerate(edges):
        incident.setdefault(u, []).append(i)
        incident.setdefault(v, []).append(i)
    alive = [True] * len(edges)
    degree = {n: len(ix) for n, ix in incident.items()}
    todo = [n for n, d in degree.items() if d == 1 and n not in keep]
    while todo:
        node = todo.pop()
        if degree.get(node) != 1:
            continue
        for i in incident[node]:
            if not alive[i]:
                continue
            alive[i] = False
            u, v, _info = edges[i]
            for end in (u, v):
                degree[end] -= 1
                if end != node and degree[end] == 1 and end not in keep:
                    todo.append(end)
    picked = [info for i, (_u, _v, info) in enumerate(edges) if alive[i]]
    return _selected_copper_mm(pcb_data, net_id, picked, detail) + die


def _loops_off_one_node(infos, pad_nodes, walk_nodes, picked):
    """The edge infos of copper the 2-pad walk left out that the cleanup
    keeps (#1704): a loop meeting the pad-to-pad path at ONE node, with a
    piece of a segment the walk uses in it.

    The walk takes the shortest path, so it leaves out every loop. A loop
    that rejoins the path at two nodes is a second way between them, which
    the cleanup collapses to one. A loop that meets it at one node is not:
    it is a track that runs on past a corner and comes back along itself,
    where the return leg's far end lands on the outbound segment, which is
    cut there. The cleanup removes copper in whole segments (and a dead
    end's tail), so it cannot take out the overshoot of a segment the path
    runs along, nor, since a return leg's removal would leave that
    overshoot's end dangling, the return leg: KiCad charges both. A loop
    made only of segments the walk does not touch (a ring hanging off the
    path) the cycle prune and the dead-end sweep do remove, and it stays
    out."""
    in_walk = {id(i) for i in picked if i}
    walk_segs = {id(i[1]) for i in picked if i and i[0] == 'track'}
    hubs = {h for hs in pad_nodes.values() for h in hs}
    out_edges = [(u, v, info) for (u, v), lst in infos.items() for _w, info in lst
                 if info and id(info) not in in_walk]
    if not out_edges:
        return []
    # trim the dead ends (leaves that are not pads), as the cleanup does;
    # what is left of the walk's leftovers is loops
    deg: Dict[int, int] = {}
    for (u, v), lst in infos.items():
        for _w, info in lst:
            if info is not None:
                deg[u] = deg.get(u, 0) + 1
                deg[v] = deg.get(v, 0) + 1
    incident: Dict[int, List[int]] = {}
    for i, (u, v, _info) in enumerate(out_edges):
        incident.setdefault(u, []).append(i)
        incident.setdefault(v, []).append(i)
    alive = [True] * len(out_edges)
    todo = [n for n in incident if deg.get(n) == 1 and n not in hubs]
    while todo:
        node = todo.pop()
        if deg.get(node) != 1:
            continue
        for i in incident.get(node, ()):
            if alive[i]:
                alive[i] = False
                for end in out_edges[i][:2]:
                    deg[end] -= 1
                    if end != node and deg[end] == 1 and end not in hubs:
                        todo.append(end)
    # each loop: the left-out copper joined through nodes OFF the path, and
    # the path nodes it meets
    on_path = set(walk_nodes) | hubs
    parent: Dict[int, int] = {}

    def find(x):
        parent.setdefault(x, x)
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x
    loop = [i for i, a in enumerate(alive) if a]
    for i in loop:
        u, v, _info = out_edges[i]
        if u not in on_path and v not in on_path:
            parent[find(u)] = find(v)
    groups: Dict[object, List[int]] = {}
    for i in loop:
        u, v, _info = out_edges[i]
        off = u if u not in on_path else (v if v not in on_path else None)
        groups.setdefault(('chord', i) if off is None else find(off), []).append(i)
    picked_more = []
    for ids in groups.values():
        meets = {n for i in ids for n in out_edges[i][:2] if n in on_path}
        if len(meets) != 1:
            continue                    # a second way between two path nodes
        loop_infos = [out_edges[i][2] for i in ids]
        if any(info[0] == 'track' and id(info[1]) in walk_segs for info in loop_infos):
            picked_more.extend(loop_infos)
    return picked_more


def _pad_pair_walk(adjacency, infos, pad_nodes, pad_a, pad_b, nodes=None):
    """The edge infos of the shortest walk of `_net_track_graph` from
    `pad_a`'s hubs to `pad_b`'s, or None when the two are not joined.
    `nodes`, when given, is filled with the nodes the walk passes."""
    import heapq
    starts = pad_nodes.get(id(pad_a)) or []
    goals = set(pad_nodes.get(id(pad_b)) or [])
    if not starts or not goals:
        return None
    dist = {n: 0.0 for n in starts}
    prev: Dict[int, int] = {}
    heap = [(0.0, i, n) for i, n in enumerate(starts)]
    heapq.heapify(heap)
    counter = len(starts)
    end = None
    while heap:
        d, _, node = heapq.heappop(heap)
        if d > dist.get(node, float('inf')) + 1e-12:
            continue
        if node in goals:
            end = node
            break
        for nxt, w in adjacency.get(node, ()):
            nd = d + w
            if nd < dist.get(nxt, float('inf')) - 1e-12:
                dist[nxt] = nd
                prev[nxt] = node
                heapq.heappush(heap, (nd, counter, nxt))
                counter += 1
    if end is None:
        return None
    picked = []
    if nodes is not None:
        nodes.append(end)
    while end in prev:
        u = prev[end]
        if nodes is not None:
            nodes.append(u)
        lst = infos.get((min(u, end), max(u, end))) or [(0.0, None)]
        picked.append(min(lst, key=lambda wi: wi[0])[1])
        end = u
    return picked


def net_match_pad_to_die(pcb_data: PCBData, net_id: int,
                         mode: str = 'total', attr: str = 'die_length',
                         pads=None) -> float:
    """The pad-to-die term `net_match_length` adds in `mode` (#1248), in mm:
    every pad of the net for 'total' (KiCad's DRC), the measured pad pair for
    'pin_pair' (`pin_pair_pads(pcb_data, net_id, pads)`, the pads that path
    joins; KiCad's tuner adds its start and end pads').

    `attr='die_delay'` sums the same pads' delays instead, in ps -- the time
    twin over the same pad choice, never a converted length."""
    _sum = pad_to_die_delay if attr == 'die_delay' else pad_to_die_length
    if mode == 'pin_pair':
        return _sum(pin_pair_pads(pcb_data, net_id, pads) or ())
    if mode != 'total':
        raise ValueError(f"net_match_length: unknown mode {mode!r} "
                         f"(expected 'total' or 'pin_pair')")
    return _sum((getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id))


def _track_reaches_pad_at(pad, x: float, y: float, half_width: float,
                          tolerance: float) -> bool:
    """Does a track point at (x, y), half_width wide, touch `pad`'s copper?
    check_connected's endpoint rule (#1629): the round cap reaches the
    pad's exact outline (rotation, roundrect corners, custom polygons), not
    only the pad's axis box."""
    reach = max(half_width - 1e-6, tolerance)
    if abs(x - pad.global_x) > pad.size_x / 2 + pad.size_y / 2 + reach \
            or abs(y - pad.global_y) > pad.size_x / 2 + pad.size_y / 2 + reach:
        return False
    if not getattr(pad, 'shape', None) or (pad.size_x <= 0 and pad.size_y <= 0):
        return _pad_holds_point(pad, x, y, tolerance)
    return _point_to_pad_distance()(x, y, pad) <= reach


def _pad_outline_crossings(s, ux: float, uy: float, length: float, pad,
                           tolerance: float) -> List[float]:
    """The distances along segment `s` (unit direction (ux, uy), `length`
    mm) where its centreline crosses `pad`'s copper outline (#1867), the
    exact outline `check_drc.point_to_pad_distance` grades (rotation,
    rounded corners, custom polygons): sampled every 5 um inside the pad's
    bounding circle, each change from outside to inside bisected. A crossing
    within `tolerance` of either end is left out, as every other cut is."""
    dist = _point_to_pad_distance()
    reach = math.hypot(pad.size_x, pad.size_y) / 2
    for poly in getattr(pad, 'polygons', None) or ():
        for (x, y) in poly:
            reach = max(reach, math.hypot(x - pad.global_x, y - pad.global_y))
    fx, fy = s.start_x - pad.global_x, s.start_y - pad.global_y
    b = fx * ux + fy * uy
    disc = b * b - (fx * fx + fy * fy - reach * reach)
    if disc <= 0:
        return []
    lo = max(0.0, -b - math.sqrt(disc))
    hi = min(length, -b + math.sqrt(disc))
    if hi <= lo:
        return []

    def inside(t: float) -> bool:
        return dist(s.start_x + ux * t, s.start_y + uy * t, pad) <= 0.0

    out = []
    steps = max(2, int(math.ceil((hi - lo) / 0.005)))
    t_prev, in_prev = lo, inside(lo)
    for k in range(1, steps + 1):
        t = lo + (hi - lo) * k / steps
        in_t = inside(t)
        if in_t != in_prev:
            a, z = t_prev, t                 # a has in_prev, z has in_t
            for _ in range(50):
                mid = (a + z) / 2
                if inside(mid) == in_prev:
                    a = mid
                else:
                    z = mid
            cross = (a + z) / 2
            if tolerance < cross < length - tolerance:
                out.append(cross)
        t_prev, in_prev = t, in_t
    return out


def _segment_crossings(segments) -> Dict[int, List[Tuple[float, float]]]:
    """id(segment) -> the points where another segment of the same layer
    CROSSES its centreline (#1705).

    Two same-layer tracks that cross mid-span overlap in copper and KiCad
    joins them, but neither has an endpoint on the other, so a T-junction cut
    never meets them. check_connected unions such a pair with the same
    `segments_intersect` test (#1279 review)."""
    from geometry_utils import segments_intersect
    out: Dict[int, List[Tuple[float, float]]] = {}
    by_layer: Dict[str, list] = {}
    for s in segments:
        by_layer.setdefault(s.layer, []).append(
            (min(s.start_x, s.end_x), max(s.start_x, s.end_x),
             min(s.start_y, s.end_y), max(s.start_y, s.end_y), s))
    for items in by_layer.values():
        items.sort(key=lambda it: it[0])
        for i, (ax0, ax1, ay0, ay1, a) in enumerate(items):
            for bx0, bx1, by0, by1, b in items[i + 1:]:
                if bx0 > ax1:
                    break
                if by0 > ay1 or by1 < ay0:
                    continue
                if not segments_intersect(a.start_x, a.start_y, a.end_x, a.end_y,
                                          b.start_x, b.start_y, b.end_x, b.end_y):
                    continue
                dax, day = a.end_x - a.start_x, a.end_y - a.start_y
                dbx, dby = b.end_x - b.start_x, b.end_y - b.start_y
                den = dax * dby - day * dbx
                if abs(den) < 1e-15:
                    continue      # collinear overlap: the endpoint cuts meet it
                t = ((b.start_x - a.start_x) * dby - (b.start_y - a.start_y) * dbx) / den
                pt = (a.start_x + t * dax, a.start_y + t * day)
                out.setdefault(id(a), []).append(pt)
                out.setdefault(id(b), []).append(pt)
    return out


def _net_track_graph(pcb_data: PCBData, net_id: int, pads,
                     tolerance: float = 0.02, detail: Optional[dict] = None,
                     through=frozenset(), charge_end_joints: bool = False):
    """(adjacency, pad_nodes) over ONE net's track copper, with `pads` attached.

    The weighted graph `pin_pair_path_length` walks (see its docstring for the
    joining rules); `pad_nodes` maps id(pad) to the pad's per-layer hub nodes.
    None when the net has no segments at all.

    Copper joins where it touches, as check_connected and KiCad have it
    (#1629): a track node joins a pad when its round cap reaches the pad's
    exact outline, and a via when its copper reaches the via's -- a track
    passing the via mid-span is cut at the foot of the via's centre (#1969)
    -- a via joins a pad its copper overlaps, two of `pads`
    whose copper touches on a shared layer join each other, and two tracks
    of a layer whose centrelines cross meet at the crossing (#1705).

    `through` is the ids of the `pads` a walk only PASSES (#1867): a track
    is cut where its centreline crosses such a pad's outline (as at a via's
    edge), and each join to the pad -- a track node, a via, another passed
    pad -- is charged its straight distance to the pad's centre, as a via's
    is; a pad a walk starts or ends on joins at no cost, and so does a
    passed pad whose copper touches one (directly or through other passed
    pads: one terminal, #1629). With `charge_end_joints` (#2224, the
    pin-pair walk) a node where a run only goes on (two track pieces: a
    joint or a bend) is charged its straight distance to such a pad's
    centre, and a track is cut where it crosses its outline; a track end or
    a branch point still joins it at no cost. Splitting a run makes only
    such two-piece nodes, so it cannot shorten the walk.

    `detail`, when given, is filled with what each edge IS, for a measure
    that reads the copper a walk selected (`_selected_copper_mm`):
    'edges' maps (low node, high node) to [(weight, info)], info one of
    ('track', segment, t0, t1) -- the piece of `segment` from t0 to t1 mm
    along it -- ('via_join', via, node), ('barrel', via), ('pad', pad),
    ('pad_pad',) or ('via_pad', via); 'node_xy' is each node's (x, y, layer)
    and 'hub_joins' maps a pad hub to the track nodes it joins.
    """
    segments = [s for s in pcb_data.segments if s.net_id == net_id]
    if not segments:
        return None

    # Point interning: endpoints within `tolerance` are ONE node (the same
    # coincidence rule check_connected unions at). Bucketing on round(x/tol)
    # would NOT do -- two points 2 um apart straddling a bucket edge land in
    # different buckets, which silently breaks the walk at a joint.
    q = max(tolerance, 1e-9)
    _buckets: Dict[Tuple[int, int, str], List[Tuple[float, float, int]]] = {}
    _node_xy: List[Tuple[float, float, str]] = []

    def key(x: float, y: float, layer: str, own: bool = False) -> int:
        """The node of a point: one within `tolerance`. OWN: an end of a piece
        of a curve (`curved`, below) keeps a node of its own, joined to those
        within `tolerance` at its distance from them: on one node its two
        ends would lose the piece, and a point between two nodes would leave
        them parted."""
        bx, by = int(math.floor(x / q)), int(math.floor(y / q))
        near = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for (ex, ey, nid) in _buckets.get((bx + dx, by + dy, layer), ()):
                    off = math.hypot(ex - x, ey - y)
                    if off <= tolerance:
                        if not own:
                            return nid
                        near.append((off, nid))
        near.sort()
        if near and near[0][0] <= 1e-6:
            return near[0][1]
        nid = len(_node_xy)
        _node_xy.append((x, y, layer))
        _buckets.setdefault((bx, by, layer), []).append((x, y, nid))
        for off, other in near:
            add_edge(nid, other, off)
            by_it.setdefault(nid, {nid}).add(other)
            by_it.setdefault(other, {other}).add(nid)
        return nid

    by_it: Dict[int, set] = {}      # (of a curve's nodes: who is within `tolerance`)
    pieces: Dict[int, set] = {}     # (...and where the tracks at each node go)
    adjacency: Dict[int, List[Tuple[int, float]]] = {}
    edge_infos = {} if detail is not None else None
    hub_joins: Dict[int, List[int]] = {}

    def add_edge(n1, n2, w: float, info=None):
        if n1 == n2:
            return
        adjacency.setdefault(n1, []).append((n2, w))
        adjacency.setdefault(n2, []).append((n1, w))
        if edge_infos is not None:
            edge_infos.setdefault((min(n1, n2), max(n1, n2)), []).append((w, info))

    # each track node's half width: a node's copper is its track's round cap
    half_w: Dict[int, float] = {}

    copper_layers = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
    from kicad_parser import pad_is_plated_through

    # Vias and the two pads are DISCS of copper, not points: a track ends
    # anywhere inside them, not on their centre (real boards miss the centre by
    # tens of um). Each disc is a landing zone -- any segment node inside it
    # joins (a via's at its distance from the centre, below), and a segment
    # passing THROUGH it gets split there so a via mid-run is reachable.
    discs = []  # (cx, cy, radius, layers, hit_test, kind, obj)
    for v in pcb_data.vias:
        if v.net_id != net_id or len(v.layers or ()) < 2:
            continue
        # The via's copper by its TYPE (found reviewing #1268): every layer
        # for a through via whatever its pair, the run between the ends for a
        # typed blind/micro one.
        from geometry_utils import via_copper_layers, via_end_layers
        spanned = (via_copper_layers(v, copper_layers) if copper_layers
                   else list(via_end_layers(v)))
        radius = max((getattr(v, 'size', 0) or 0) / 2, tolerance)
        # #1969: a track point `hw` wide joins where its copper reaches the
        # via's, the reach check_connected and a pad's join (above) use --
        # not only where its centreline is inside the via's radius
        discs.append((v.x, v.y, radius, spanned,
                      lambda x, y, hw=0.0, _v=v, _r=radius: math.hypot(
                          x - _v.x, y - _v.y) <= _r + max(hw - 1e-6, tolerance),
                      'via', v))
    for pad in pads:
        pad_layers = [l for l in expand_pad_layers(pad.layers, copper_layers)]
        radius = max(pad.size_x, pad.size_y) / 2
        discs.append((pad.global_x, pad.global_y, radius, pad_layers,
                      lambda x, y, hw=0.0, _p=pad: _track_reaches_pad_at(
                          _p, x, y, hw, tolerance),
                      'pad', pad))

    # #1629: two of `pads` whose copper touches on a shared copper layer are
    # one terminal (check_connected's _pads_join) -- a module's two
    # overlapping same-number pads, a pad stacked on another.
    pad_pad_contacts = []          # (pad, pad, [shared layers])
    _pad_discs = [d for d in discs if d[5] == 'pad']
    if len(_pad_discs) > 1:
        from check_connected import _pads_join
        for i, (ax, ay, ar, alayers, _ah, _ak, pa) in enumerate(_pad_discs):
            for (bx, by, br, blayers, _bh, _bk, pb) in _pad_discs[i + 1:]:
                if math.hypot(ax - bx, ay - by) > (math.hypot(pa.size_x, pa.size_y)
                                                   + math.hypot(pb.size_x, pb.size_y)) / 2 + tolerance:
                    continue
                common = [l for l in alayers if l in blayers]
                if common and _pads_join(pa, pb, tolerance):
                    pad_pad_contacts.append((pa, pb, common))
    if through:
        # #1867 with #1629: a passed pad whose copper touches a pad the walk
        # ends on -- directly or through other such pads -- is one terminal
        # with it (a module's overlapping twin of that pad), so it is that
        # end's copper and joins free, as the end pad does
        through = set(through)
        grew = True
        while grew:
            grew = False
            for pa, pb, _common in pad_pad_contacts:
                for passed_pad, other in ((pa, pb), (pb, pa)):
                    if id(passed_pad) in through and id(other) not in through:
                        through.discard(id(passed_pad))
                        grew = True

    # Cut each segment at every T-junction (another segment's endpoint on its
    # interior), at every point where another segment of the layer CROSSES it,
    # and at every disc it passes through, then chain the pieces.
    endpoints_by_layer: Dict[str, List[Tuple[float, float]]] = {}
    for s in segments:
        endpoints_by_layer.setdefault(s.layer, []).extend(
            [(s.start_x, s.start_y), (s.end_x, s.end_y)])
    crossings = _segment_crossings(segments)

    # The pieces of a CURVE: an arc is read as sixteen chords or more, and those
    # of a small one are no longer than `tolerance`, as are the tracks another
    # program draws a curve with -- one beside the other. A short piece that
    # stands alone is no curve: the link from a track's end to its pad's centre,
    # which the clean-up folds away, is one place with them, as ever.
    short = [s for s in segments if 1e-9 <= segment_length(s) <= tolerance]
    ends = Counter((x, y, s.layer) for s in short
                   for x, y in {(s.start_x, s.start_y), (s.end_x, s.end_y)})
    curved = {id(s) for s in short if ends[s.start_x, s.start_y, s.layer] > 1
              or ends[s.end_x, s.end_y, s.layer] > 1}

    # (they come last: their ends find those of the others)
    for s in sorted(segments, key=lambda s: id(s) in curved):
        length = segment_length(s)
        if length < 1e-9:
            continue
        ux = (s.end_x - s.start_x) / length
        uy = (s.end_y - s.start_y) / length
        cuts = [0.0, length]

        def _project(px: float, py: float, max_perp: float):
            """Along-segment distance where (px, py) meets this segment, or
            None when it is farther off the line than max_perp."""
            t = (px - s.start_x) * ux + (py - s.start_y) * uy
            if t <= tolerance or t >= length - tolerance:
                return None
            perp = abs(-(px - s.start_x) * uy + (py - s.start_y) * ux)
            return t if perp <= max_perp else None

        for (px, py) in endpoints_by_layer.get(s.layer, ()) + crossings.get(id(s), []):
            t = _project(px, py, tolerance)
            if t is not None:
                cuts.append(t)
        for (cx, cy, radius, dlayers, _hit, kind, _obj) in discs:
            if s.layer not in dlayers:
                continue
            # #1969: a track whose copper overlaps a via's is cut at the foot
            # of the via's centre, so the via joins it there
            t = _project(cx, cy, radius + (max((s.width or 0.0) / 2 - 1e-6, tolerance)
                                           if kind == 'via' else tolerance))
            if t is not None:
                cuts.append(t)
            if kind == 'pad' and (charge_end_joints or id(_obj) in through):
                # #1867: a passed pad is cut where the track crosses its
                # outline, as a via is at its edge, so a walk across it is
                # charged from that edge straight to the centre (#2224: and
                # with charge_end_joints an end pad, for a run that goes on
                # to its centre)
                cuts.extend(_pad_outline_crossings(s, ux, uy, length, _obj,
                                                   tolerance))
            if kind == 'via':
                # #1583: and where it crosses the via's edge, so a run ending
                # inside the via reaches the centre in a straight line from
                # there -- the copper a via-centre bridge leaves
                # (close_soft_joints), and the line KiCad 10.0.4+ measures
                fx, fy = s.start_x - cx, s.start_y - cy
                b = fx * ux + fy * uy
                disc = b * b - (fx * fx + fy * fy - radius * radius)
                if disc > 0:
                    for t in (-b - math.sqrt(disc), -b + math.sqrt(disc)):
                        if tolerance < t < length - tolerance:
                            cuts.append(t)

        cuts.sort()
        for t1, t2 in zip(cuts, cuts[1:]):
            if t2 - t1 < 1e-9:
                continue
            n1 = key(s.start_x + ux * t1, s.start_y + uy * t1, s.layer, id(s) in curved)
            n2 = key(s.start_x + ux * t2, s.start_y + uy * t2, s.layer, id(s) in curved)
            add_edge(n1, n2, t2 - t1, ('track', s, t1, t2))
            pieces.setdefault(n1, set()).add(n2)
            pieces.setdefault(n2, set()).add(n1)
            for n in (n1, n2):
                half_w[n] = max(half_w.get(n, 0.0), (s.width or 0.0) / 2)

    # Attach each disc: one synthetic node per layer it spans, joined to every
    # segment node inside its copper on that layer -- a pad at no cost, a via
    # at the node's distance from its centre (#1583): KiCad runs a track into
    # a via only through the centre, so a track ending inside the barrel off
    # its centre is charged from where it enters the via's copper (cut above)
    # straight to the centre -- the bridge close_soft_joints lays there -- and
    # a matcher that joined it for free matched the pair to a length KiCad
    # never measures. A via's barrel then
    # links its own per-layer nodes at the stackup between them (so a walk
    # through it is charged the span it walks, once); a plated pad barrel
    # links its layers at no cost.
    def _new_node(x: float, y: float, layer: str) -> int:
        nid = len(_node_xy)
        _node_xy.append((x, y, layer))
        return nid

    # A via-in-pad (#1314): a via whose centre lies in one of `pads` -- the
    # same landing test a track end gets -- joins that pad on every layer
    # both carry. Without it the pad's hubs met only TRACK nodes, so a via
    # centred in an SMD pad whose tracks leave on an inner layer never reached
    # its pad: board_score read imx6ulz's DQ3/DQ7 as "not joined by track
    # copper" and left the whole length group ungraded, though KiCad measured
    # both nets. Since #1629 a via joins a pad its COPPER overlaps
    # (check_connected's via-in-pad rule): a barrel overlapping a pad's edge
    # with its centre outside joins it, as KiCad's connectivity has it.
    via_pad_contacts = []          # (via, pad, [layers both carry])
    via_contact_layers: Dict[int, set] = {}
    for (vx, vy, vr, vlayers, _vh, vkind, via) in discs:
        if vkind != 'via':
            continue
        for (_px, _py, _pr, players, _ph, pkind, pad) in discs:
            if pkind != 'pad' or not _track_reaches_pad_at(
                    pad, vx, vy, (getattr(via, 'size', 0) or 0) / 2, tolerance):
                continue
            common = [l for l in vlayers if l in players]
            if common:
                via_pad_contacts.append((via, pad, common))
                via_contact_layers.setdefault(id(via), set()).update(common)

    track_nodes = list(adjacency.keys())
    # #2224: a node where a run only goes on -- a joint or a bend -- has two
    # neighbours on the track copper; a track end has one, a branch more. The
    # nodes of a curve within `tolerance` of one another are one place here:
    # what leaves it counts, not what joins them, or a curve in a pad would be
    # all branches, and the run through it shorter by what lies in the pad
    track_joints = {n for n, nbrs in adjacency.items()
                    if len({m for m, _w in nbrs} if n not in by_it else
                           {m for k in by_it[n] for m in pieces.get(k, ())
                            if m not in by_it[n]}) == 2}
    pad_nodes: Dict[int, List[int]] = {}
    hubs_by_obj: Dict[int, Dict[str, int]] = {}
    _half_inner = _release_key(length_measure_release()) >= (10, 0, 2)
    _via_height = via_height_in_length(pcb_data)     # #1731
    for (cx, cy, radius, dlayers, hit, kind, obj) in discs:
        layer_nodes: Dict[str, int] = {}
        for layer in dlayers:
            hub = _new_node(cx, cy, layer)
            joined = False
            for node in track_nodes:
                nx, ny, nlayer = _node_xy[node]
                if nlayer != layer:
                    continue
                if kind == 'via':
                    if hit(nx, ny, half_w.get(node, 0.0)):
                        add_edge(hub, node, math.hypot(nx - cx, ny - cy),
                                 ('via_join', obj, node))
                        joined = True
                elif hit(nx, ny, half_w.get(node, 0.0)):
                    charged = (id(obj) in through
                               or (charge_end_joints and node in track_joints))
                    add_edge(hub, node, math.hypot(nx - cx, ny - cy)
                             if charged else 0.0, ('pad', obj))
                    hub_joins.setdefault(hub, []).append(node)
                    joined = True
            if joined or kind == 'pad' \
                    or layer in via_contact_layers.get(id(obj), ()):
                layer_nodes[layer] = hub

        if kind == 'via':
            # #1623: each step at the stackup between its two layers, as
            # KiCad charges a span (BOARD_STACKUP::GetLayerDistance, from
            # 10.0.2 half of each inner copper layer ending it -- so the steps
            # of a walk sum to its span), not a flat share of the via's whole
            # span; the flat share only where the stackup names a step's
            # layers no more
            steps = [_stackup_height_nm(pcb_data, l1, l2, _half_inner) / _NM_PER_MM
                     if _via_height else 0.0
                     for l1, l2 in zip(dlayers, dlayers[1:])]
            if _via_height and len(dlayers) > 1 and not all(steps):
                span = _stackup_height_nm(pcb_data, dlayers[0], dlayers[-1],
                                          _half_inner) / _NM_PER_MM
                steps = [span / (len(dlayers) - 1)] * len(steps)
            for (l1, l2), step in zip(zip(dlayers, dlayers[1:]), steps):
                if l1 in layer_nodes and l2 in layer_nodes:
                    add_edge(layer_nodes[l1], layer_nodes[l2], step, ('barrel', obj))
                elif l1 in layer_nodes or l2 in layer_nodes:
                    # An intermediate layer with no copper of this net still has
                    # to be walked THROUGH -- keep the chain intact.
                    for l in (l1, l2):
                        layer_nodes.setdefault(l, _new_node(cx, cy, l))
                    add_edge(layer_nodes[l1], layer_nodes[l2], step, ('barrel', obj))
        else:
            hubs = list(layer_nodes.values())
            if pad_is_plated_through(obj) and len(hubs) > 1:
                for other in hubs[1:]:
                    add_edge(hubs[0], other, 0.0, ('pad_pad',))
            pad_nodes[id(obj)] = hubs
        hubs_by_obj[id(obj)] = layer_nodes

    for via, pad, common in via_pad_contacts:
        vh, ph = hubs_by_obj.get(id(via), {}), hubs_by_obj.get(id(pad), {})
        for layer in common:
            if layer in vh and layer in ph:
                add_edge(vh[layer], ph[layer],
                         math.hypot(via.x - pad.global_x, via.y - pad.global_y)
                         if id(pad) in through else 0.0, ('via_pad', via))
    for pa, pb, common in pad_pad_contacts:
        ha, hb = hubs_by_obj.get(id(pa), {}), hubs_by_obj.get(id(pb), {})
        for layer in common:
            if layer in ha and layer in hb:
                add_edge(ha[layer], hb[layer],
                         math.hypot(pa.global_x - pb.global_x,
                                    pa.global_y - pb.global_y)
                         if id(pa) in through or id(pb) in through else 0.0,
                         ('pad_pad',))

    if detail is not None:
        detail.update(edges=edge_infos, node_xy=_node_xy, hub_joins=hub_joins,
                      half_w=half_w)
    return adjacency, pad_nodes


def _selected_copper_mm(pcb_data: PCBData, net_id: int, picked, detail,
                        release: Optional[str] = None) -> float:
    """The length KiCad's length DRC measures for the copper a walk of
    `_net_track_graph` selected (#1623), in mm: `picked` is the walk's edge
    infos (`detail['edges']`). Each segment piece is kept as the part of its
    segment the walk covers (the whole segment where it covers all of it),
    each via the walk passes through is kept, and a track the walk joins to a
    via off its centre is given the straight bridge from there to the centre
    that the post-route cleanup lays on a length-graded net
    (close_soft_joints). The pieces are then measured by
    `kicad_net_length_nm`, so pad interiors, merges and via heights read as
    KiCad reads them."""
    import dataclasses
    node_xy = detail['node_xy']
    half_w = detail.get('half_w') or {}
    pieces: Dict[int, list] = {}
    vias: Dict[int, Via] = {}
    bridges: List[Segment] = []
    for info in picked:
        kind = info[0] if info else None
        if kind == 'track':
            _k, seg, t0, t1 = info
            pieces.setdefault(id(seg), [seg, []])[1].append((t0, t1))
        elif kind == 'via_join':
            _k, via, node = info
            vias[id(via)] = via
            x, y, layer = node_xy[node]
            if math.hypot(x - via.x, y - via.y) > 1e-6:
                bridges.append(Segment(start_x=x, start_y=y, end_x=via.x,
                                       end_y=via.y,
                                       width=2 * half_w.get(node, 0.05) or 0.1,
                                       layer=layer, net_id=net_id))
        elif kind in ('barrel', 'via_pad'):
            vias[id(info[1])] = info[1]
    order = {id(s): i for i, s in enumerate(pcb_data.segments) if s.net_id == net_id}
    segs: List[Segment] = []
    for seg, spans in sorted(pieces.values(), key=lambda p: order.get(id(p[0]), 0)):
        length = segment_length(seg)
        merged: List[List[float]] = []
        for a, b in sorted(spans):
            if merged and a <= merged[-1][1] + 1e-9:
                merged[-1][1] = max(merged[-1][1], b)
            else:
                merged.append([a, b])
        for a, b in merged:
            if a <= 1e-9 and b >= length - 1e-9:
                segs.append(seg)
                continue
            ux = (seg.end_x - seg.start_x) / length
            uy = (seg.end_y - seg.start_y) / length
            segs.append(dataclasses.replace(
                seg, start_x=seg.start_x + ux * a, start_y=seg.start_y + uy * a,
                end_x=seg.start_x + ux * b, end_y=seg.start_y + uy * b,
                start_x_str='', start_y_str='', end_x_str='', end_y_str=''))
    pads = (getattr(pcb_data, 'pads_by_net', None) or {}).get(net_id) or []
    return kicad_net_length_nm(pcb_data, segs + bridges, list(vias.values()),
                               pads, release) / _NM_PER_MM


# ---------------------------------------------------------------------------
# A diff pair's WRITTEN copper: coupled length and skew, as KiCad measures
# them (#1303)
# ---------------------------------------------------------------------------
# route_diff used to call a pair 'coupled' because both members had a result,
# and its intra-pair matcher measured lengths off its own result dict. On
# imx6ulz DQS0 both were wrong at once: the seam re-ask had replaced the
# coupled middle with two single-ended routes (P on In2.Cu, N on B.Cu: 0 mm
# coupled) and the matcher lengthened the leg that was already 4.5 mm longer.
# These read the board instead, with KiCad's own DRC definitions, so a pair's
# outcome, its intra-match status, board_score and check_drc all agree with
# what KiCad reports for the same copper.

#: KiCad's DRC epsilon (ADVANCED_CFG m_DRCEpsilon, 0.0005 mm): a coupled
#: segment pair's gap is out of a diff_pair_gap window only beyond it.
KICAD_DRC_EPSILON_MM = 0.0005


def kicad_grades_shortfall(shortfall_mm: float) -> bool:
    """Whether KiCad's DRC reports a clearance ``shortfall_mm`` short (the
    clearance asked minus the gap there is): it measures in whole nm, as
    check_drc reads a shortfall (``round(req - gap, 6)``), and reports one
    only beyond its absolute epsilon, KICAD_DRC_EPSILON_MM -- check_drc's
    grade at ``--clearance-margin-mm`` set to it."""
    return round(shortfall_mm, 6) > KICAD_DRC_EPSILON_MM


class CopperIndex:
    """Every copper item of a board by layer, on a coarse grid, for the
    coupling test's "is anything between P and N" question. Build one per
    board state and pass it to each `diff_pair_coupling` call of a sweep."""

    CELL = 1.0

    def __init__(self, pcb_data: PCBData):
        self.pcb_data = pcb_data
        copper = list(getattr(pcb_data.board_info, 'copper_layers', None) or [])
        self.copper_layers = copper
        self._cells: Dict[Tuple[str, int, int], List[Tuple[str, object]]] = {}
        from geometry_utils import via_on_layer
        from paste_apertures import pad_has_copper
        for s in pcb_data.segments:
            hw = (s.width or 0) / 2
            self._add(s.layer, ('seg', s),
                      min(s.start_x, s.end_x) - hw, min(s.start_y, s.end_y) - hw,
                      max(s.start_x, s.end_x) + hw, max(s.start_y, s.end_y) + hw)
        for v in pcb_data.vias:
            r = (v.size or 0) / 2
            for layer in copper or list(v.layers or ()):
                if via_on_layer(v, layer):
                    self._add(layer, ('via', v), v.x - r, v.y - r, v.x + r, v.y + r)
        for pads in (getattr(pcb_data, 'pads_by_net', None) or {}).values():
            for p in pads:
                self._add_pad(p, copper, pad_has_copper(p))
        # Net-0 pads are not in pads_by_net on every parse path; walk the
        # footprints for those (a pad is indexed once, keyed by identity).
        seen = {id(it[1]) for lst in self._cells.values() for it in lst if it[0] == 'pad'}
        for fp in (getattr(pcb_data, 'footprints', None) or {}).values():
            for p in getattr(fp, 'pads', None) or ():
                if id(p) not in seen:
                    seen.add(id(p))
                    self._add_pad(p, copper, pad_has_copper(p))

    def _add_pad(self, p, copper, has_copper):
        r = max(p.size_x, p.size_y) / 2 * 1.5
        layers = set(expand_pad_layers(p.layers, copper)) if has_copper else set()
        if (p.drill or 0) > 0:
            layers |= set(copper)      # a hole pierces every copper layer
        for layer in layers:
            self._add(layer, ('pad', p), p.global_x - r, p.global_y - r,
                      p.global_x + r, p.global_y + r)

    def _add(self, layer, item, x0, y0, x1, y1):
        c = self.CELL
        for i in range(int(math.floor(x0 / c)), int(math.floor(x1 / c)) + 1):
            for j in range(int(math.floor(y0 / c)), int(math.floor(y1 / c)) + 1):
                self._cells.setdefault((layer, i, j), []).append(item)

    def near(self, layer, x0, y0, x1, y1):
        """Items whose bbox cell overlaps the box, each once."""
        c, seen = self.CELL, set()
        for i in range(int(math.floor(x0 / c)), int(math.floor(x1 / c)) + 1):
            for j in range(int(math.floor(y0 / c)), int(math.floor(y1 / c)) + 1):
                for it in self._cells.get((layer, i, j), ()):
                    if id(it[1]) not in seen:
                        seen.add(id(it[1]))
                        yield it


def _coupling_blocked(index: 'CopperIndex', layer: str, chk, ends, parent_p,
                      parent_n, hits=None) -> bool:
    """KiCad's "is there anything between the segments suspected to be
    coupled" test (extractDiffPairCoupledItems): does the zero-width segment
    `chk` (nearestN -> nearestP, mm) touch any copper item on `layer` other
    than the two parents? A track or via is ignored when it touches one of
    the four coupled-span ENDS (directly connected), a pad when either parent
    track exits it (one end inside, one outside). Zones are not in KiCad's
    item tree, so they are not tested here either."""
    from geometry_utils import point_to_segment_distance, segment_to_segment_distance
    (ax, ay), (bx, by) = chk
    pad = 0.5
    for kind, obj in index.near(layer, min(ax, bx) - pad, min(ay, by) - pad,
                                max(ax, bx) + pad, max(ay, by) + pad):
        if obj is parent_p or obj is parent_n:
            continue
        if kind == 'seg':
            hw = (obj.width or 0) / 2
            if any(point_to_segment_distance(ex, ey, obj.start_x, obj.start_y,
                                             obj.end_x, obj.end_y) <= hw
                   for ex, ey in ends) and not getattr(obj, 'graphic', False):
                continue
            if segment_to_segment_distance(ax, ay, bx, by, obj.start_x, obj.start_y,
                                           obj.end_x, obj.end_y) < hw:
                if hits is None:
                    return True
                hits.append((kind, obj))
        elif kind == 'via':
            r = (obj.size or 0) / 2
            if any(math.hypot(ex - obj.x, ey - obj.y) <= r for ex, ey in ends):
                continue
            if point_to_segment_distance(obj.x, obj.y, ax, ay, bx, by) < r:
                if hits is None:
                    return True
                hits.append((kind, obj))
        else:
            from check_drc import point_to_pad_distance, segment_pad_gap

            def _exits(t):
                return ((point_to_pad_distance(t.start_x, t.start_y, obj) <= 1e-9)
                        != (point_to_pad_distance(t.end_x, t.end_y, obj) <= 1e-9))
            if _exits(parent_p) or _exits(parent_n):
                continue
            from paste_apertures import pad_has_copper
            on_copper = (pad_has_copper(obj) and layer in
                         expand_pad_layers(obj.layers, index.copper_layers))
            if on_copper and segment_pad_gap(ax, ay, bx, by, obj) <= 1e-9:
                if hits is None:
                    return True
                hits.append((kind, obj))
                continue
            if (obj.drill or 0) > 0:
                hx = obj.hole_x if getattr(obj, 'hole_x', None) is not None else obj.global_x
                hy = obj.hole_y if getattr(obj, 'hole_y', None) is not None else obj.global_y
                if point_to_segment_distance(hx, hy, ax, ay, bx, by) < obj.drill / 2:
                    if hits is None:
                        return True
                    hits.append((kind, obj))
    return bool(hits)


def diff_pair_coupling(pcb_data: PCBData, p_net_id: int, n_net_id: int,
                       gap_min: Optional[float] = None,
                       gap_max: Optional[float] = None,
                       epsilon: float = KICAD_DRC_EPSILON_MM,
                       index: Optional['CopperIndex'] = None,
                       p_tracks=None, n_tracks=None,
                       obstruction: bool = True, diagnostics: bool = False) -> Dict:
    """How much of a diff pair's TRACK copper is coupled, as KiCad's DRC
    decides it (drc_test_provider_diff_pair_coupling.cpp, KiCad 10.0.0), in mm.

    For every P track and every N track on the same layer: the two must be
    PARALLEL in KiCad's integer sense (their lines do not intersect inside the
    int32 coordinate range, `kicad_seg.intersects(lines=True)`), and the parts
    of them that face each other (`common_parallel_projection`) are a coupled
    candidate. Its gap is the distance between those parts minus the two half
    widths (KiCad truncates it to whole nm). A candidate counts when nothing
    else lies between P and N there (`_coupling_blocked`) and, when a window
    is given, its gap is inside `[gap_min - epsilon, gap_max + epsilon]`; it
    adds the length of its N part. Every candidate counts, not only the
    nearest N track, exactly as KiCad sums them.

    Returns {'coupled_mm', 'length_p_mm', 'length_n_mm', 'uncoupled_mm',
    'coupled_by_layer', 'arc_chords'}. `uncoupled_mm` is KiCad's
    diff_pair_uncoupled "actual": max(P, N track length) - coupled. Track
    lengths are tracks only -- KiCad's coupling test counts no via barrel and
    no pad-to-die. `arc_chords` counts the pair's tracks parsed from an
    `(arc ...)`: the parser linearises those, and KiCad couples arcs on their
    own path, so a nonzero count means the figures are approximate.

    With diagnostics=True, also return obstruction_detail. The ordinary
    result remains the KiCad-compatible count. Detail separately clips
    obstacles to the open gap strip. It is advisory and excludes zones,
    like CopperIndex. Use with obstruction enabled and a complete board.
    See coupling_detail for the approximation and aggregation rules.

    The gap window is the caller's: check_drc passes the binding
    diff_pair_gap constraint (KiCad's), route_diff the gap the pair was routed
    at. With no window every parallel facing span with nothing between counts,
    as KiCad counts it under a rule that sets no gap.

    `p_tracks` / `n_tracks` measure copper that is not on the board yet (a
    candidate route); `obstruction=False` skips the "anything between" test,
    which needs the board (`pcb_data` may then be None).
    """
    from kicad_seg import (iu, intersects, common_parallel_projection,
                           nearest_points, norm, sq_len)

    def _tracks(nid):
        return [s for s in pcb_data.segments
                if s.net_id == nid and not getattr(s, 'graphic', False)]

    if p_tracks is None:
        p_tracks = _tracks(p_net_id)
    if n_tracks is None:
        n_tracks = _tracks(n_net_id)
    p_tracks, n_tracks = list(p_tracks), list(n_tracks)

    def _pts(s):
        return (iu(s.start_x), iu(s.start_y)), (iu(s.end_x), iu(s.end_y))

    def _total(tracks):
        # PCB_TRACK::GetLength() is a double; KiCad sums it into an int, so
        # every addition truncates.
        tot = 0
        for s in tracks:
            a, b = _pts(s)
            tot = int(tot + math.hypot(b[0] - a[0], b[1] - a[1]))
        return tot

    len_p, len_n = _total(p_tracks), _total(n_tracks)
    eps = iu(epsilon)
    lo = None if gap_min is None or gap_min < 0 else iu(gap_min)
    hi = None if gap_max is None or gap_max < 0 else iu(gap_max)
    n_by_layer: Dict[str, list] = {}
    for s in n_tracks:
        a, b = _pts(s)
        if sq_len(a, b) > 2:
            n_by_layer.setdefault(s.layer, []).append((s, a, b))

    detail = None
    if diagnostics:
        if not obstruction or (index is None and pcb_data is None):
            raise ValueError("coupling diagnostics require obstruction and a board or index")
        from coupling_detail import CouplingDetail
        detail = CouplingDetail()
    coupled, by_layer = 0, {}
    for sp in p_tracks:
        pa, pb = _pts(sp)
        if sq_len(pa, pb) <= 2:
            continue
        for sn, na, nb in n_by_layer.get(sp.layer, ()):
            if intersects(pa, pb, na, nb, lines=True):
                continue                      # not parallel (or collinear)
            clip = common_parallel_projection(pa, pb, na, nb)
            if clip is None:
                continue
            ca, cb, da, db = clip
            near_p, near_n, d2 = nearest_points(ca, cb, da, db)
            gap = int(math.sqrt(d2)) - (iu(sp.width) + iu(sn.width)) // 2
            if lo is not None and gap < lo - eps:
                continue
            if hi is not None and gap > hi + eps:
                continue
            if obstruction:
                if index is None:
                    index = CopperIndex(pcb_data)
                ends = [(q[0] / 1e6, q[1] / 1e6) for q in (da, db, ca, cb)]
                chk = ((near_n[0] / 1e6, near_n[1] / 1e6),
                       (near_p[0] / 1e6, near_p[1] / 1e6))
                hits = [] if detail is not None else None
                blocked = _coupling_blocked(index, sp.layer, chk, ends, sp, sn, hits)
                if detail is not None:
                    detail.add(index, sp, sn, ends, chk, hits, gap / 1e6,
                               norm(db[0] - da[0], db[1] - da[1]) / 1e6)
                if blocked:
                    continue
            length = norm(db[0] - da[0], db[1] - da[1])
            coupled += length
            by_layer[sp.layer] = by_layer.get(sp.layer, 0) + length

    uuids: Dict[str, int] = {}
    for s in p_tracks + n_tracks:
        if getattr(s, 'uuid', ''):
            uuids[s.uuid] = uuids.get(s.uuid, 0) + 1
    arcs = sum(n for n in uuids.values() if n > 1)
    return {**({'obstruction_detail': detail.report()} if detail is not None else {}),
            'coupled_mm': coupled / 1e6,
            'length_p_mm': len_p / 1e6, 'length_n_mm': len_n / 1e6,
            'uncoupled_mm': (max(len_p, len_n) - coupled) / 1e6,
            'coupled_by_layer': {k: v / 1e6 for k, v in sorted(by_layer.items())},
            'layers_p': sorted({s.layer for s in p_tracks}),
            'layers_n': sorted({s.layer for s in n_tracks}),
            'arc_chords': arcs}


#: above this many segments a net is not searched for self-overlap
SELF_OVERLAP_MAX_SEGMENTS = 2000
#: two passes count as running along each other within this angle (sine)
_SELF_OVERLAP_SIN = 0.0872          # 5 degrees


def net_self_overlap(pcb_data: PCBData, net_id: int):
    """Where a net's track copper runs ALONG ITSELF (#1873): two same-layer
    pieces, within 5 degrees of parallel, whose copper overlaps -- their
    centre lines closer than half the two widths together -- over more than
    the narrower track's width: one strip of copper laid twice. A leg that
    comes back along its own coupled middle has it; a straight continuation,
    a bend and a T-junction do not.

    The stretch counted is where that holds, not the whole length the two
    pieces run side by side: two passes that converge are counted from where
    their copper meets. Tracks of one width overlap when their centre lines
    are closer than that width; a narrow pass that lies inside a wider track
    of the net, or only overlaps its edge, is counted too. Which way the
    second piece runs does not matter: a branch that leaves the first at
    under 5 degrees, or crosses it, is counted while the two overlap.

    Returns (total mm laid twice, rows), each row {'layer', 'a', 'b' (the two
    pieces' end points), 'centre_gap_mm' (at its narrowest over the stretch),
    'along_mm', 'width_mm' (the narrower track's)}; (None, []) for a net with more than
    SELF_OVERLAP_MAX_SEGMENTS segments (not searched). A length-match measure
    that sums all of a net's copper, as KiCad's does, counts such a stretch
    twice."""
    segs = [s for s in pcb_data.segments
            if s.net_id == net_id and not getattr(s, 'graphic', False)
            and math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) > 1e-9]
    if len(segs) > SELF_OVERLAP_MAX_SEGMENTS:
        return None, []
    rows, total = [], 0.0
    for i, a in enumerate(segs):
        ax, ay = a.end_x - a.start_x, a.end_y - a.start_y
        la = math.hypot(ax, ay)
        ux, uy = ax / la, ay / la
        for b in segs[i + 1:]:
            if b.layer != a.layer:
                continue
            bx, by = b.end_x - b.start_x, b.end_y - b.start_y
            lb = math.hypot(bx, by)
            vx, vy = bx / lb, by / lb
            # how fast a point moving along `a` leaves `b`'s line: the sine
            # of the angle between the two pieces
            drift = vx * uy - vy * ux
            if abs(drift) > _SELF_OVERLAP_SIN:
                continue
            w = min(a.width or 0.0, b.width or 0.0)
            if w <= 0.0:
                continue
            reach = ((a.width or 0.0) + (b.width or 0.0)) / 2.0
            t0 = (b.start_x - a.start_x) * ux + (b.start_y - a.start_y) * uy
            t1 = (b.end_x - a.start_x) * ux + (b.end_y - a.start_y) * uy
            lo, hi = max(0.0, min(t0, t1)), min(la, max(t0, t1))
            if hi - lo <= w:
                continue
            # the point of `a` at t stands off0 + drift * t from `b`'s line;
            # keep the part of [lo, hi] where that is inside `reach`
            off0 = vx * (a.start_y - b.start_y) - vy * (a.start_x - b.start_x)
            if abs(drift) < 1e-12:
                if abs(off0) >= reach - 1e-9:
                    continue
            else:
                ta, tb = sorted(((-reach - off0) / drift, (reach - off0) / drift))
                lo, hi = max(lo, ta), min(hi, tb)
                if hi - lo <= w:
                    continue
            e0, e1 = off0 + drift * lo, off0 + drift * hi
            gap = 0.0 if e0 * e1 < 0 else min(abs(e0), abs(e1))
            if gap >= reach - 1e-9:
                continue
            rows.append({'layer': a.layer,
                         'a': [(round(a.start_x, 4), round(a.start_y, 4)),
                               (round(a.end_x, 4), round(a.end_y, 4))],
                         'b': [(round(b.start_x, 4), round(b.start_y, 4)),
                               (round(b.end_x, 4), round(b.end_y, 4))],
                         'centre_gap_mm': round(gap, 4), 'along_mm': round(hi - lo, 4),
                         'width_mm': round(w, 4)})
            total += hi - lo
    return round(total, 4), rows


def diff_pair_skew(pcb_data: PCBData, p_net_id: int, n_net_id: int,
                   tolerance: float = 0.02) -> Dict:
    """A pair's P/N lengths and their skew as KiCad's skew DRC measures them
    (#1303): each member's `net_match_length(mode='total')` -- track copper,
    KiCad's via spans and every pad's pad-to-die -- and |P - N|. A member
    whose pads are not joined by track copper reads None, and so does the
    skew: not routed yet is not a length (#1246)."""
    lp = net_match_length(pcb_data, p_net_id, 'total', tolerance=tolerance)
    ln = net_match_length(pcb_data, n_net_id, 'total', tolerance=tolerance)
    return {'match_p_mm': lp, 'match_n_mm': ln,
            'skew_mm': None if lp is None or ln is None else abs(lp - ln)}


def diff_pair_copper(pcb_data: PCBData, p_net_id: int, n_net_id: int,
                     gap_min: Optional[float] = None,
                     gap_max: Optional[float] = None,
                     index: Optional['CopperIndex'] = None) -> Dict:
    """`diff_pair_coupling` and `diff_pair_skew` in one record, rounded to
    0.1 um for reporting: what a routed pair's copper delivers (#1303)."""
    out = diff_pair_coupling(pcb_data, p_net_id, n_net_id, gap_min, gap_max,
                             index=index)
    out.update(diff_pair_skew(pcb_data, p_net_id, n_net_id))
    for k, v in list(out.items()):
        if isinstance(v, float):
            out[k] = round(v, 4)
    out['coupled_by_layer'] = {k: round(v, 4) for k, v in out['coupled_by_layer'].items()}
    return out


def routable_pad_count(pcb_data: PCBData, net_id: int, off_board=None) -> int:
    """Number of the net's pads that sit ON the board -- the pads the router can
    actually reach as endpoints. Off-board pads (#291) are dropped before
    routing, so they don't count. Pass a shared `off_board` predicate
    (check_drc.make_off_board_test) to avoid rebuilding it per net."""
    pads = pcb_data.pads_by_net.get(net_id, ())
    if off_board is None:
        return len(pads)
    return sum(1 for p in pads if not off_board(p.global_x, p.global_y))


def filter_routable_nets(pcb_data: PCBData, net_ids: List[Tuple[str, int]]
                         ) -> List[Tuple[str, int]]:
    """Drop nets with <2 ON-BOARD pads from a [(name, id), ...] routing list and
    warn LOUDLY, listing them -- a 0/1-endpoint net can never complete a
    connection, so attempting it only wastes the router (bus_pirate5 ground for
    ~3h on nets whose pads were all read as off-board). Counts on-board pads so
    it catches BOTH genuinely <2-pad nets AND nets whose pads are off-board /
    outside a mis-parsed outline. Returns the kept list."""
    from check_drc import make_off_board_test
    off_board = make_off_board_test(pcb_data.board_info)
    skipped = [(nm, nid) for (nm, nid) in net_ids
               if routable_pad_count(pcb_data, nid, off_board) < 2]
    if skipped:
        print("\n" + "=" * 64)
        print(f"WARNING: {len(skipped)} net(s) have fewer than 2 routable (on-board) "
              f"pads and CANNOT be routed -- skipping them (a connection needs "
              f">=2 endpoints):")
        for nm, nid in skipped:
            total = len(pcb_data.pads_by_net.get(nid, ()))
            onb = routable_pad_count(pcb_data, nid, off_board)
            extra = f" ({total-onb} off-board)" if onb < total else ""
            print(f"    - {nm} (net {nid}): {onb} on-board pad(s){extra}")
        print("  If a net you expected to route is here, its pads may be off-board "
              "or the Edge.Cuts outline mis-parsed -- check the board outline.")
        print("=" * 64)
        skip_ids = {nid for _nm, nid in skipped}
        return [(nm, nid) for (nm, nid) in net_ids if nid not in skip_ids]
    return net_ids


def log_net_health(pcb_data: PCBData, log=print) -> Tuple[int, int, int]:
    """Emit one warning line per problematic net -- for the GUI Log tab (and CLI).

    Flags, per net (skipping KiCad's `unconnected-*` single-pin nets):
      * fewer than 2 ON-BOARD pads  -> unroutable (a route needs >=2 endpoints);
      * some (but not all) pads off the board edge -> likely a placement mistake.
    Also emits board-level parse warnings first: no Edge.Cuts outline, or an
    outline so mis-parsed that most pads read as off-board (the bus_pirate5 class,
    where a bad inner contour made every pad look off-board). Call at board load
    so issues surface before routing. Returns (n_unroutable, n_offboard, n_parse).
    """
    from check_drc import make_off_board_test
    bi = pcb_data.board_info
    n_parse = 0
    if not getattr(bi, 'board_bounds', None):
        n_parse += 1
        log("WARNING: board outline (Edge.Cuts) did not parse -- board bounds "
            "unknown; off-board / edge checks unavailable.")
    off_board = make_off_board_test(bi)
    all_pads = [(p.global_x, p.global_y)
                for pads in pcb_data.pads_by_net.values() for p in pads]
    if off_board and all_pads:
        frac = sum(1 for x, y in all_pads if off_board(x, y)) / len(all_pads)
        if frac > 0.4:
            n_parse += 1
            log(f"WARNING: {frac*100:.0f}% of pads read as OFF-BOARD -- the Edge.Cuts "
                f"outline is probably mis-parsed (bad cutout / open contour); the "
                f"per-net warnings below may be spurious until the outline is fixed.")

    n_unroutable = n_offboard = 0
    for nid, net in pcb_data.nets.items():
        if nid <= 0 or not net.name or net.name.lower().startswith('unconnected-'):
            continue
        pads = pcb_data.pads_by_net.get(nid, [])
        n_off = sum(1 for p in pads if off_board(p.global_x, p.global_y)) if off_board else 0
        n_on = len(pads) - n_off
        if n_on < 2:
            n_unroutable += 1
            extra = f" ({n_off} off-board)" if n_off else ""
            log(f"WARNING: net '{net.name}' has {n_on} on-board pad(s) of "
                f"{len(pads)}{extra} -- cannot be routed (needs >=2 endpoints).")
        elif n_off:
            n_offboard += 1
            log(f"WARNING: net '{net.name}' has {n_off}/{len(pads)} pad(s) off the "
                f"board edge.")
    return n_unroutable, n_offboard, n_parse


_JUMPER_DECL_CACHE = {}


def multipad_unconnected_to_route(pcb_data) -> dict:
    """{net name: pad count} of the auto-named no-connect nets ('unconnected-*')
    with >=2 pads that the wildcard must route (#1405).

    Such a net is one footprint's same-number pads (a connector's shield or
    mounting tabs, a reversible footprint's doubled pins). KiCad counts it
    unconnected unless copper joins the pads or the footprint DECLARES them
    jumpered (``duplicate_pad_numbers_are_jumpers`` / ``jumper_pad_groups``),
    in which case the part itself is the conductor and nothing is routed.
    Single-pad nets have nothing to join and are never returned, and neither
    is a net whose pads lie on SEVERAL footprints: one auto-name shared by
    separate parts' no-connect pins (copies of a board panelised with one set
    of references), which routing would join across the copies
    (``check_connected.pads_on_one_footprint``).
    """
    from check_connected import (read_jumper_declarations,
                                 pads_joined_inside_parts, pads_on_one_footprint)
    cands = {}
    for nid, net in pcb_data.nets.items():
        nm = net.name or ''
        if nid > 0 and nm.lower().startswith('unconnected-'):
            pads = pcb_data.pads_by_net.get(nid, [])
            if len(pads) >= 2 and pads_on_one_footprint(pads):
                cands[nm] = pads
    if not cands:
        return {}
    path = getattr(pcb_data, 'source_path', '') or ''
    decls = {}
    if path and os.path.isfile(path):
        key = (path, os.path.getmtime(path))
        if key not in _JUMPER_DECL_CACHE:
            _JUMPER_DECL_CACHE.clear()
            _JUMPER_DECL_CACHE[key] = read_jumper_declarations(path)
        decls = _JUMPER_DECL_CACHE[key]
    return {nm: len(pads) for nm, pads in cands.items()
            if not (decls and pads_joined_inside_parts(pads, decls))}


def expand_net_patterns(pcb_data: PCBData, patterns: List[str],
                        exclude_unconnected: bool = True,
                        quiet: bool = False) -> List[str]:
    """
    Expand wildcard patterns to matching net names.

    Patterns can include * and ? wildcards (fnmatch style).
    Example: "Net-(U2A-DATA_*)" matches Net-(U2A-DATA_0), Net-(U2A-DATA_1), etc.

    Patterns starting with "!" are exclusion patterns - they remove matching
    nets from the result. Process order matters: include patterns add nets,
    exclude patterns remove them.
    Example: "*" "!GND" "!VCC" - all nets except GND and VCC

    A "!"-pattern that verbatim names an existing net is treated as a literal
    inclusion of that (active-low) net, and "\\!FOO" is an escaped literal "!FOO",
    so active-low nets like !RESET / !MIX_BYPASS stay routable by name (issue #177).

    Args:
        pcb_data: PCB data with nets and pads
        patterns: List of net name patterns (may include wildcards)
        exclude_unconnected: If True (default), exclude "unconnected-*" nets
        quiet: If True, print only what is wrong with a pattern (it matched
            nothing, or an unqualified exclusion took a namesake): no match
            counts, no implied-'*' note, no board-wide unconnected-* advice.
            For callers that resolve many patterns and report the totals
            themselves (#1146's keep-away rules).

    Returns list of unique net names in sorted order for patterns,
    preserving order of non-pattern names.
    """
    # Collect net names from both pcb.nets and pads_by_net
    all_net_names = set(net.name for net in pcb_data.nets.values() if net.name)
    # Also include net names from pads (for nets not in pcb.nets)
    for pads in pcb_data.pads_by_net.values():
        for pad in pads:
            if pad.net_name:
                all_net_names.add(pad.net_name)
                break  # Only need one pad's net_name per net

    # Filter out unconnected nets (KiCad pins not connected in schematic)
    # and empty net names. Literal-name lookups ("does not exist" check,
    # did-you-mean) still see the unfiltered set, so explicitly naming an
    # 'unconnected-*' net works without a spurious warning (#513 item 7).
    unfiltered_net_names = set(all_net_names)
    if exclude_unconnected:
        all_net_names = {name for name in all_net_names
                        if name and not name.lower().startswith('unconnected-')}
        # #1405: an 'unconnected-*' net with >=2 pads (a reversible footprint's
        # doubled pins, a connector's shield or mounting tabs) is joined by
        # nothing unless its footprint DECLARES the pads jumpered -- KiCad
        # counts it unconnected, so the wildcard routes it.
        _multi_nc = multipad_unconnected_to_route(pcb_data)
        all_net_names |= set(_multi_nc)
        if _multi_nc and not quiet:
            _lst = ', '.join(f"'{n}' ({c} pads)" for n, c in sorted(_multi_nc.items())[:8])
            print(f"Note: {len(_multi_nc)} multi-pad 'unconnected-*' net(s) join the "
                  f"wildcard: {_lst}. KiCad counts each one unconnected unless "
                  f"its footprint declares the same-number pads jumpered "
                  f"(#1405, #513 item 7).")

    known_net_names = unfiltered_net_names
    _known_frozen = frozenset(known_net_names)
    all_net_names = list(all_net_names)

    # #513 item 19: an exclusion-ONLY pattern list means "everything else".
    # A bare "!GND" used to match ZERO nets ("No nets matched the given
    # patterns!") instead of the obvious intent -- imply the '*' inclusion.
    def _is_exclusion(rp):
        return (rp.startswith('!') and not rp.startswith('\\!')
                and rp not in known_net_names)
    if patterns and all(_is_exclusion(rp) for rp in patterns):
        if not quiet:
            print("Exclusion-only net patterns given: implying '*' "
                  "(everything except the exclusions)")
        patterns = ['*'] + list(patterns)
    result = []
    seen = set()
    excluded = set()

    def _did_you_mean(name: str) -> str:
        """Suggest real nets a mistyped literal probably meant - hierarchical
        names carry a leading slash ('/GND'), which users routinely drop, and
        a silently no-op exclusion defeats the coverage invariant (issue #292:
        core1106_cam routed its plane nets as traces because '!GND' matched
        nothing while the board's net is '/GND')."""
        want = name.lstrip('/')
        close = sorted(n for n in known_net_names
                       if n.lstrip('/') == want or n.rsplit('/', 1)[-1] == want)
        return f" (did you mean {', '.join(repr(c) for c in close[:3])}?)" if close else ""

    def _namesakes(pat: str, label: str) -> None:
        """Say so when a literal names one net (named_net) that other nets end
        in too: they are not taken, and a caller who meant them names them."""
        one = named_net(pat, known_net_names)
        if one is None or quiet:
            return
        others = sorted(n for n in known_net_names if n != one and n.rsplit('/', 1)[-1] == pat)
        if others:
            print(f"{label} names the net '{one}' alone; {len(others)} other net(s) end in "
                  f"'{pat}': {', '.join(others[:5])}{' ...' if len(others) > 5 else ''} -- "
                  f"name them to take them too")

    for raw_pattern in patterns:
        # Classify the pattern: exclusion ("!FOO"), escaped literal ("\!FOO"), or
        # plain include. A "!FOO" that verbatim names a real net is a literal
        # active-low include, not an exclusion (issue #177).
        is_exclude = False
        if raw_pattern.startswith('\\!'):
            pattern = raw_pattern[1:]                      # escaped literal "!FOO"
        elif raw_pattern.startswith('!') and raw_pattern not in known_net_names:
            is_exclude = True
            pattern = raw_pattern                          # handled in exclusion branch
        else:
            pattern = raw_pattern                          # include (covers literal "!FOO" nets)

        # Check for exclusion pattern (starts with !)
        # Both branches below resolve through net_pattern_matches, so the
        # unqualified spelling ('!GND') excludes the board's sheet-qualified
        # '/GND' instead of silently matching nothing (#292/#493) -- and a
        # literal that is a net's own name names that net alone (named_net).
        if is_exclude:
            exclude_pattern = pattern[1:]  # Remove the !
            matches = [name for name in all_net_names
                       if net_pattern_matches(name, exclude_pattern,
                                              _known_frozen)]
            _namesakes(exclude_pattern, f"Exclusion '!{exclude_pattern}'")
            is_wildcard = '*' in exclude_pattern or '?' in exclude_pattern
            if matches:
                label = (f"Exclusion pattern '!{exclude_pattern}'" if is_wildcard
                         else f"Exclusion '!{exclude_pattern}'")
                if not quiet:
                    print(f"{label} matched {len(matches)} net(s): "
                          f"{', '.join(sorted(matches)[:5])}"
                          f"{' ...' if len(matches) > 5 else ''}")
                # #513 item 19: with no net of the literal's own name (named_net),
                # the #292 trailing-path-component rule takes every sheet's net
                # ending in it, and some may be DISTINCT nets that need copper
                # (a sheet-local GND of two pads). Warn when an unqualified
                # literal exclusion matched several differently-qualified nets.
                if not is_wildcard:
                    _exact = {exclude_pattern, '/' + exclude_pattern.lstrip('/')}
                    _others = [m for m in matches if m not in _exact
                               and m.lstrip('/') != exclude_pattern.lstrip('/')]
                    if _others:
                        print(f"  WARNING: unqualified exclusion "
                              f"'!{exclude_pattern}' ALSO excluded "
                              f"{len(_others)} distinct net(s) sharing the "
                              f"leaf name: {', '.join(sorted(_others)[:5])}"
                              f"{' ...' if len(_others) > 5 else ''}. If any "
                              f"is a separate net that needs routing, exclude "
                              f"by fully-qualified name instead (#513 item 19).")
            else:
                label = ("Exclusion pattern" if is_wildcard else "Exclusion")
                print(f"WARNING: {label} '!{exclude_pattern}' matched no nets"
                      f"{_did_you_mean(exclude_pattern)}")
            if not is_wildcard:
                # Keep the literal in `excluded` too, so a later literal include
                # of the same spelling stays suppressed even when it named no net.
                excluded.add(exclude_pattern)
            for name in matches:
                excluded.add(name)
                if name in seen:
                    result.remove(name)
                    seen.remove(name)
        else:
            matches = sorted([name for name in all_net_names
                              if net_pattern_matches(name, pattern, _known_frozen)
                              and name not in excluded])
            _namesakes(pattern, f"'{pattern}'")
            if '*' in pattern or '?' in pattern:
                if not matches:
                    print(f"Warning: Pattern '{pattern}' matched no nets")
                elif not quiet:
                    print(f"Pattern '{pattern}' matched {len(matches)} nets")
                for name in matches:
                    if name not in seen:
                        result.append(name)
                        seen.add(name)
            elif matches:
                # Literal that resolves to real net(s) -- including the
                # sheet-qualified form of an unqualified spelling.
                for name in matches:
                    if name not in seen:
                        result.append(name)
                        seen.add(name)
            elif pattern in known_net_names:
                # Literal naming a real net that the wildcard pool filtered out
                # (an 'unconnected-*' no-connect): explicit naming includes it
                # without the spurious does-not-exist warning (#513 item 7).
                if pattern not in seen and pattern not in excluded:
                    result.append(pattern)
                    seen.add(pattern)
            else:
                # Literal naming no net: preserved as-is (callers may pass names
                # this board does not carry) with the long-standing warning.
                if pattern not in seen and pattern not in excluded:
                    result.append(pattern)
                    seen.add(pattern)
                    print(f"WARNING: Net '{pattern}' does not exist on this board"
                          f"{_did_you_mean(pattern)}")

    return result


# --------------------------------------------------------- component filters

_REF_GLOB_CHARS = '*?['


@dataclass
class ComponentNetSelection:
    """What :func:`nets_for_components` resolved a set of ref patterns to.

    `unmatched_patterns` is the field that exists so a typo'd reference can be
    reported as such: selecting nets by component and getting nothing back is
    otherwise indistinguishable from "this component has no routable nets".
    """
    net_names: List[str]           # selected nets, sorted
    net_ids: List[int]             # the same nets as ids, sorted
    matched_refs: List[str]        # footprint references the patterns matched
    unmatched_patterns: List[str]  # patterns that matched no footprint at all
    excluded_names: List[str]      # nets dropped by `exclude_patterns`, sorted


def component_ref_matches(ref: str, pattern: str, match: str = 'glob') -> bool:
    """Match one footprint reference against one pattern.

    Both modes send a pattern carrying an fnmatch metacharacter (``*?[``) through
    fnmatch. They differ only in what a BARE token means:

      ``glob``       bare token is an EXACT reference -- 'U1' does NOT match 'U10'
      ``substring``  bare token is a substring        -- 'U1' matches 'U10', 'U100'

    ``substring`` is the GUI Comp Filter's long-standing behaviour, and it is the
    right reading there: it narrows a visible list as you type. ``glob`` is what
    the CLI has always done, where the filter decides what copper gets placed and
    a silently-included extra footprint is a real hazard.

    Matching is case-insensitive, via ``fnmatchcase`` on upper-cased inputs so a
    pattern resolves identically on Windows (where plain ``fnmatch`` case-folds
    against the platform rules) and on POSIX (where it does not).
    """
    if not ref or not pattern:
        return False
    ref_u, pat_u = ref.upper(), pattern.upper()
    if any(c in pattern for c in _REF_GLOB_CHARS):
        return fnmatch.fnmatchcase(ref_u, pat_u)
    if match == 'substring':
        return pat_u in ref_u
    return ref_u == pat_u


def suggest_component_refs(refs, pattern: str, limit: int = 3) -> str:
    """" (did you mean 'U3', 'U4'?)" for a reference pattern that matched nothing."""
    if not pattern or not refs:
        return ""
    close = difflib.get_close_matches(pattern.upper(),
                                      {r.upper(): r for r in refs}, n=limit, cutoff=0.6)
    by_upper = {r.upper(): r for r in refs}
    names = [by_upper[c] for c in close if c in by_upper]
    return f" (did you mean {', '.join(repr(n) for n in names)}?)" if names else ""


def nets_for_components(pcb_data: PCBData,
                        patterns,
                        *,
                        mode: str = 'any',
                        match: str = 'glob',
                        exclude_patterns: Optional[List[str]] = None
                        ) -> ComponentNetSelection:
    """Nets touching the footprints matched by `patterns` (issue #537).

    This is the single implementation of "the nets of these components". It
    replaced four divergent ones that disagreed about the only question that
    matters -- whether 'U1' also means U10, U12 and U100 -- so the same request
    selected different nets on the CLI, in the GUI, and in a replayed plan.
    Callers pick the policy explicitly via `match` (see
    :func:`component_ref_matches`) instead of inheriting whichever loop they
    happened to be written next to.

    mode:
      ``any``       net has >=1 pad on a matched footprint (the historical
                    behaviour of every call site, and the default)
      ``between``   net reaches >=2 DISTINCT matched footprints -- the wires
                    running between the selected parts. Note this is stricter
                    than ">=2 matched pads": two pads of one net on a single
                    matched footprint run between nothing.
      ``internal``  EVERY pad of the net is on a matched footprint -- the nets
                    that do not leave the selected block. Beware that this is
                    near-empty for a SINGLE selected footprint, which reads as a
                    bug rather than as the correct answer it is.

    `exclude_patterns` (e.g. POWER_NET_EXCLUSION_PATTERNS) drops matching nets
    from the result and reports them in `excluded_names`, so a caller can say
    what it dropped rather than dropping it silently.
    """
    if isinstance(patterns, str):
        patterns = [patterns]
    patterns = [p.strip() for p in (patterns or []) if p and p.strip()]
    if mode not in ('any', 'between', 'internal'):
        raise ValueError(f"nets_for_components: bad mode {mode!r}")
    if match not in ('glob', 'substring'):
        raise ValueError(f"nets_for_components: bad match {match!r}")
    if not patterns:
        return ComponentNetSelection([], [], [], [], [])

    # Every reference the board carries. `footprints` is the authoritative list,
    # but pads carry `component_ref` independently, so union both -- a pattern is
    # only "matched nothing" if it misses everything a pad could name.
    all_refs = set(pcb_data.footprints or {})
    for pads in pcb_data.pads_by_net.values():
        for pad in pads:
            if pad.component_ref:
                all_refs.add(pad.component_ref)

    matched_refs: Set[str] = set()
    unmatched: List[str] = []
    for pattern in patterns:
        hits = {r for r in all_refs if component_ref_matches(r, pattern, match)}
        if hits:
            matched_refs |= hits
        else:
            unmatched.append(pattern)

    selected: List[Tuple[str, int]] = []
    for net_id, pads in pcb_data.pads_by_net.items():
        if net_id <= 0 or not pads:
            continue
        on_matched = [p for p in pads if p.component_ref in matched_refs]
        if not on_matched:
            continue
        if mode == 'between':
            if len({p.component_ref for p in on_matched}) < 2:
                continue
        elif mode == 'internal':
            if len(on_matched) != len(pads):
                continue
        net = pcb_data.nets.get(net_id)
        name = (net.name if net and net.name else None) or pads[0].net_name
        if name:
            selected.append((name, net_id))

    excluded: List[str] = []
    if exclude_patterns:
        kept = []
        for name, net_id in selected:
            if any(p and fnmatch.fnmatchcase(name.upper(), p.upper())
                   for p in exclude_patterns):
                excluded.append(name)
            else:
                kept.append((name, net_id))
        selected = kept

    return ComponentNetSelection(
        net_names=sorted({n for n, _ in selected}),
        net_ids=sorted({i for _, i in selected}),
        matched_refs=sorted(matched_refs),
        unmatched_patterns=unmatched,
        excluded_names=sorted(set(excluded)),
    )


def identify_power_nets(pcb_data: PCBData,
                        patterns: List[str],
                        widths: List[float]) -> Dict[int, float]:
    """
    Identify power nets and map them to track widths based on pattern matching.

    Each pattern in `patterns` corresponds to a width in `widths` at the same index.
    Nets are matched against patterns in order; the first matching pattern determines
    the width. This allows priority ordering (e.g., specific nets before wildcards).

    Args:
        pcb_data: Parsed PCB data with net information
        patterns: Glob patterns for power nets (e.g., ['*GND*', '*VCC*', '+*V'])
        widths: Track widths in mm corresponding to each pattern

    Returns:
        Dict mapping net_id to track width for matched nets

    Example:
        identify_power_nets(pcb, ['*GND*', '*VCC*'], [0.4, 0.5])
        # Returns {5: 0.4, 12: 0.4, 7: 0.5} if nets 5,12 match GND and 7 matches VCC
    """
    if len(patterns) != len(widths):
        raise ValueError(f"patterns ({len(patterns)}) and widths ({len(widths)}) must have same length")

    power_net_widths: Dict[int, float] = {}

    # Collect all net names and IDs
    for net_id, net in pcb_data.nets.items():
        if not net.name or net_id == 0:
            continue

        # Check patterns in order - first match wins
        for pattern, width in zip(patterns, widths):
            if fnmatch.fnmatchcase(net.name, pattern):
                power_net_widths[net_id] = width
                break

    return power_net_widths


# Ground-net family recognized for GND return-via placement (issue #379). A
# board's ground is spelled many ways; an exact 'GND' match silently disabled
# --gnd-vias on '/GND' (KiCad's hierarchical sheet-path form), 'GNDA', 'DGND',
# 'GND_D', 'GND1', etc. These suffix-style names (A/D/P + GND) do not start with
# 'GND', so they need an explicit set alongside the 'GND*' prefix test.
_GND_SUFFIX_NAMES = frozenset({'AGND', 'DGND', 'PGND'})


def _gnd_base(name: str) -> str:
    """Net name normalized for GND matching: hierarchical sheet-path prefix
    dropped ('/sheet/GND' -> 'GND', '/GND' -> 'GND'), upper-cased."""
    return name.rsplit('/', 1)[-1].upper()


def is_ground_net_name(name: str) -> bool:
    """True if a net name is in the GND family (GND, /GND, GNDA, AGND, DGND,
    PGND, GND_D, GND1, ...); the sheet-path prefix is stripped first (#379).

    A NAME alone, and not the answer to "is this net a ground of the board":
    that is `list_nets.board_grounds`, which knows VSS, a ground that only the
    parts' pins tell, and that `GND_DET` is a signal. This one knows none of the
    three.
    """
    b = _gnd_base(name)
    return b.startswith('GND') or b in _GND_SUFFIX_NAMES


#: Pin-FUNCTION names that mean "supply" (#705). Lifted verbatim from the
#: closure that used to live inside `analyze_power_paths.get_power_net_
#: recommendations`, where it was unreachable to every other caller -- so the
#: placement side had no pin-level power predicate at all and issue #705's
#: channel 2 would have had to copy it. It is a power-AND-GROUND table: it was
#: written for a current-summing tool that wanted both sides of the supply, and
#: a caller that means "rail, not return" must exclude ground itself.
POWER_PIN_KEYWORDS = ('VCC', 'VDD', 'VSS', 'GND', 'VCCA', 'VSSA', 'VDDA',
                      'VDDPLL', 'VCCPLL', 'GNDPLL', 'VRH', 'VRL', 'AVDD',
                      'AVSS')


def is_supply_pintype(pintype: str) -> bool:
    """Is this pad's `pintype` a supply pin the tool should grade?

    Token-split, and BOTH halves are load-bearing. KiCad writes compound
    pintypes, and every compound spelling in the tracked corpus is
    `X+no_connect` -- 383 pads in all: 275 `passive`, 51 `bidirectional`,
    21 `tri_state`, 15 `input`, 14 `output`, 4 `open_collector` and 3
    `power_in`. (An earlier draft said 557 and 63 for the first two: those
    came from a wider board glob rather than `corpus_boards()`, and were
    overstated in the direction that flatters the argument. Only the
    load-bearing 3 was right.) So:

    * `pintype in ('power_in', 'power_out')` DROPS `power_in+no_connect`, which
      is the right answer for the wrong reason -- it would drop a
      `power_in+anything_else` too;
    * `pintype.startswith('power_in')` GRADES it, which is wrong: a pin the
      designer marked no-connect is uncovered by definition and would be
      reported forever.

    Measured, that one pad is the whole difference between "12 of 12 covered"
    and "1 uncovered" on `glasgow_revC` U30 (pad B10, `VPP_FAST`), the cleanest
    board in the corpus -- so the decision deserves a named predicate rather
    than being a side effect of `in` versus `startswith`.
    """
    tokens = (pintype or '').split('+')
    return (('power_in' in tokens or 'power_out' in tokens)
            and 'no_connect' not in tokens)


def is_supply_pinfunction(pinfunction: str, keywords=None) -> bool:
    """Is this pad's `pinfunction` a supply name? Exact match or prefix.

    Prefix is load-bearing: real boards spell the pin `VCC_14`, `GND_7`,
    `VCC_16`. `keywords` overrides the default table wholesale (the intent's
    `decaps.pin_functions`), because the failure mode is a DEFAULT entry that is
    wrong for a board and an add-only override cannot remove one.
    """
    fn = (pinfunction or '').upper()
    if not fn:
        return False
    # UPPER-CASED on both sides. The pad's value is upper-cased above, so an
    # author writing `"pin_functions": ["vcc"]` silently disabled channel 2
    # entirely -- measured on lvds_converter_dualclk, `["VCC"]` gives 3 errors
    # and `["vcc"]` gives 0, falling through to the rail-net channel. That is
    # exactly the failure the empty-list refusal was added to prevent, arriving
    # through a spelling instead of a length.
    kws = (POWER_PIN_KEYWORDS if keywords is None
           else tuple(str(k).upper() for k in keywords))
    return any(fn == kw or fn.startswith(kw) for kw in kws)


def is_power_pin(pinfunction: str, pintype: str, keywords=None) -> bool:
    """Either channel says supply. The form `analyze_power_paths` re-exports.

    Behaviour-preserving against the closure this replaces on every pad of
    every tracked board: the old form tested `pintype in ('power_in',
    'power_out')`, and the two disagree only on a compound pintype that is not
    `X+no_connect`, of which the corpus has none.
    """
    return (is_supply_pintype(pintype)
            or is_supply_pinfunction(pinfunction, keywords))


#: Net-NAME shapes that mean power or ground. Moved here from
#: `placement.groups._POWER_NET`, unchanged, so the pin rule's rail-net fallback
#: and the block-prefix grouper cannot drift apart.
#:
#: It is a PREFIX test on the sheet-path leaf, and it is loose on purpose for
#: its original job (rejecting a net as a block-name source). Read as a supply
#: test it over-matches -- the `\\d` and `pwr` and `vref` alternatives make
#: `40M_P`, `32K_N`, `2V5_3V3` and `VREF` all "power" -- and it UNDER-matches
#: the rails that matter most: it does not match `RAM_VDD`, `RAM_VDDQ` or
#: `IOVDD`, because those do not START with a supply token. Measured, that
#: under-match is why `orangecrab_ext_pll` abstains instead of grading 17 chips
#: on ground, which is the true answer -- so it is disclosed, not widened.
_POWER_NET_RE = re.compile(r'^(a?gnd|dgnd|pgnd|vcc|vdd|vss|vee|vbus|vin|vout|'
                           r'vref|pwr|\+|-|\d)', re.I)


def is_power_net_name(name: str) -> bool:
    """True if a net name LOOKS like a rail or a return, by its leaf."""
    leaf = (name or '').split('/')[-1]
    return bool(leaf) and bool(_POWER_NET_RE.match(leaf))


def resolve_gnd_net_id(pcb_data: PCBData,
                       preferred_name: Optional[str] = None
                       ) -> Tuple[Optional[int], Optional[str]]:
    """Resolve the board's ground net for GND return-via placement (issue #379).

    Returns ``(net_id, net_name)``, or ``(None, None)`` if no ground net is
    found. Priority: an explicit ``preferred_name`` (e.g. ``--gnd-via-net``: the
    net of that name, else one ending in it, case ignored) > a 'GND' > the
    shortest name of the board's grounds (`list_nets.board_grounds`, which every
    step asks: VSS too, a ground told by the parts' pins where none is named one,
    and no signal that only begins with GND). Among nets that end in one name
    the board's own is taken -- the least deep sheet path, then the most pads
    -- never a sheet's namesake by its net id: a sheet-local /Expansion/GND of
    two pads is a separate net, not the board's ground. net 0 (unconnected) is
    never a ground net.
    """
    nets = [(nid, net) for nid, net in pcb_data.nets.items()
            if nid != 0 and net.name]
    _pbn = getattr(pcb_data, 'pads_by_net', None) or {}
    npads = lambda nid: len(_pbn.get(nid, ()) or ())   # noqa: E731
    rank = lambda kv: (kv[1].name.strip('/').count('/'), -npads(kv[0]), kv[1].name, kv[0])   # noqa: E731
    if preferred_name:
        same = next(((nid, net.name) for nid, net in nets if net.name == preferred_name), None)
        if same is not None:
            return same                         # (the net of that name: named_net)
        want = _gnd_base(preferred_name)
        same = sorted(((nid, net) for nid, net in nets if _gnd_base(net.name) == want), key=rank)
        if same:
            return same[0][0], same[0][1].name
    exact = sorted(((nid, net) for nid, net in nets if _gnd_base(net.name) == 'GND'), key=rank)
    if exact:
        return exact[0][0], exact[0][1].name
    fam = ground_net_ids(pcb_data)
    if fam:
        return min(fam, key=lambda kv: (len(kv[1]), kv[0]))
    return None, None


def ground_net_ids(pcb_data: PCBData) -> List[Tuple[int, str]]:
    """[(net_id, name)] of the board's grounds (`list_nets.board_grounds`), deterministically ordered."""
    from list_nets import board_grounds
    names = board_grounds(pcb_data)
    fam = [(nid, net.name) for nid, net in pcb_data.nets.items()
           if nid != 0 and net.name in names]
    fam.sort(key=lambda kv: (len(kv[1]), kv[1], kv[0]))
    return fam


def grounds_on_its_side(pcb_data: PCBData, net_id: int) -> Optional[List[int]]:
    """The grounds a net may return to on a board whose barriers part it in
    sides no current passes between (`domains`: an isolator, a relay, the mains
    side of a supply): those of its own side, the largest first; [] for a side
    that has none, and for a net that stands on no side (an earth's, the chassis').
    None on a board of one side: any of its grounds."""
    sides = getattr(pcb_data, '_board_sides', None)
    if sides is None:
        from domains import domains
        sides = pcb_data._board_sides = domains(pcb_data)
    if len(sides) < 2:
        return None
    k, ids = sides.at.get(net_id), {n.name: i for i, n in pcb_data.nets.items()}
    return [] if k is None else [ids[g] for g in sides[k]['grounds'] if g in ids]


def ground_domain_bridges(pcb_data: PCBData) -> List[Dict]:
    """Components that deliberately TIE two ground nets together.

    A split-ground board joins its domains at exactly one point, through a
    ferrite, a 0 Ohm link or a net tie. Such a part touches BOTH grounds, so it
    must not be used to decide which domain a signal returns to -- otherwise the
    two domains look like one through it.

    Detected structurally (no datasheet needed): a populated part with exactly
    two electrically-distinct pads, one on each of two different ground-family
    nets. Net ties are included via footprint.net_tie_groups. Returns
    [{'ref', 'net_ids'}].
    """
    fam_ids = {nid for nid, _ in ground_net_ids(pcb_data)}
    bridges = []
    for ref, fp in sorted(pcb_data.footprints.items()):
        if fp.dnp:
            continue  # a no-pop link is an OPEN: it bridges nothing
        pad_nets = {p.net_id for p in fp.pads if p.net_id}
        if len(pad_nets) != 2:
            continue
        if pad_nets <= fam_ids:
            bridges.append({'ref': ref, 'net_ids': sorted(pad_nets)})
    return bridges


def resolve_ground_domains(pcb_data: PCBData) -> Dict[int, Set[str]]:
    """{ground net_id: {component refs returning to it}} (#489 §5).

    `resolve_gnd_net_id` resolves ONE board-global ground, so on a split-ground
    board with AGND + DGND and no plain 'GND' it picks one arbitrarily and the
    return-via features stitch every signal via -- analog included -- to that one
    net. That is worse than doing nothing: it can bridge the very domains the
    designer built the split to separate, while connectivity and DRC both stay
    green.

    Each ground of the board is a domain, seeded with the components that touch it.
    Bridge parts (see ground_domain_bridges) are excluded so a domain's membership
    does not leak across the split. A component touching two domains directly
    (not through a bridge) is left out of both -- it is genuinely ambiguous, and
    guessing is what caused the bug.
    """
    cached = getattr(pcb_data, '_ground_domains', None)
    if cached is not None:
        return cached

    fam = ground_net_ids(pcb_data)
    bridge_refs = {b['ref'] for b in ground_domain_bridges(pcb_data)}

    touches: Dict[str, Set[int]] = {}
    for nid, _name in fam:
        for pad in pcb_data.pads_by_net.get(nid, ()) or ():
            ref = pad.component_ref
            if not ref or ref in bridge_refs:
                continue
            touches.setdefault(ref, set()).add(nid)

    domains: Dict[int, Set[str]] = {nid: set() for nid, _ in fam}
    for ref, nids in touches.items():
        if len(nids) == 1:
            domains[next(iter(nids))].add(ref)
    pcb_data._ground_domains = domains
    return domains


def resolve_return_net_id(pcb_data: PCBData, net_id: Optional[int] = None,
                          preferred_name: Optional[str] = None
                          ) -> Tuple[Optional[int], Optional[str]]:
    """The ground net a given signal net should return to (#489 §5).

    Same contract as `resolve_gnd_net_id`, and IDENTICAL to it whenever the board
    has 0 or 1 ground domains (the overwhelmingly common case) or the caller
    passes `preferred_name` (--gnd-via-net still wins outright).

    On a board that an isolator, a relay or the like parts in sides, only a
    ground of the signal's own side: a return via of the other side's stands in
    the gap the isolator was bought for. (None, None) where its side has none.

    With several ground domains, the signal's own endpoint components decide:
    the domain shared by the components its pads sit on. Ambiguous or unknown
    falls back to the board-global answer, or to the largest ground of its side.
    """
    if preferred_name:
        return resolve_gnd_net_id(pcb_data, preferred_name)

    main, domains = resolve_gnd_net_id(pcb_data), resolve_ground_domains(pcb_data)
    if net_id is None:
        return main
    named = lambda nid: (nid, pcb_data.nets[nid].name)   # noqa: E731
    own = grounds_on_its_side(pcb_data, net_id)
    if own is not None:
        if not own:
            return None, None
        domains = {nid: refs for nid, refs in domains.items() if nid in own}
        main = main if main[0] in own else named(own[0])
    if len([d for d in domains if domains[d]]) < 2:
        return main

    refs = {p.component_ref for p in pcb_data.pads_by_net.get(net_id, ()) or ()
            if p.component_ref}
    hits = [nid for nid, members in sorted(domains.items()) if refs & members]
    return named(hits[0]) if len(hits) == 1 else main


def return_net_ids(pcb_data: PCBData, gnd_net_id: Optional[int]) -> List[int]:
    """The grounds that the return vias a run lays may stand on: GND_NET_ID, the
    one the run has picked for the board (None: it lays none), and on a board
    with several each other one a pair may return to (`resolve_return_net_id`).
    The maps of what is routed after a pair are given the vias of all of them:
    with those of the one alone, a later track ran through another's."""
    if gnd_net_id is None:
        return []
    domains = resolve_ground_domains(pcb_data)
    its = [nid for nid in sorted(domains) if domains[nid]]
    return list(dict.fromkeys([gnd_net_id, *(its if len(its) > 1 else [])]))


def describe_ground_domains(pcb_data: PCBData,
                            preferred_name: Optional[str] = None
                            ) -> Optional[str]:
    """A one-shot warning when a board has SEVERAL ground domains and the user
    has not disambiguated, or None when there is nothing to say (#489 §5)."""
    if preferred_name:
        return None
    domains = {nid: refs for nid, refs in resolve_ground_domains(pcb_data).items() if refs}
    if len(domains) < 2:
        return None
    parts = []
    for nid, refs in sorted(domains.items(), key=lambda kv: -len(kv[1])):
        net = pcb_data.nets.get(nid)
        parts.append(f"{net.name if net else nid} ({len(refs)} components)")
    bridges = ground_domain_bridges(pcb_data)
    bridge_txt = ""
    if bridges:
        bridge_txt = (" Tied by " +
                      ", ".join(b['ref'] for b in bridges[:4]) +
                      (", ..." if len(bridges) > 4 else "") + ".")
    return (f"NOTE: {len(domains)} ground domains found: {'; '.join(parts)}."
            f"{bridge_txt} Return vias are matched to each signal's own domain "
            f"from its endpoint components, on its own side of the board's barriers; "
            f"pass --gnd-via-net to force one net for the whole board.")


def gnd_candidate_names(pcb_data: PCBData) -> List[str]:
    """Ground-ish net names on the board, for a 'no GND net found' diagnostic."""
    return sorted({net.name for nid, net in pcb_data.nets.items()
                   if nid != 0 and net.name
                   and ('GND' in net.name.upper()
                        or _gnd_base(net.name) in _GND_SUFFIX_NAMES)})


def extract_diff_pair_base(net_name: str) -> Optional[Tuple[str, bool, str]]:
    """
    Extract differential pair base name and polarity from net name.

    Looks for common differential pair naming conventions:
    - name_P / name_N
    - nameP / nameN
    - name-P / name-N, name.P / name.N
    - name+ / name-
    - name_t / name_c (true/complement, common for DDR; case-insensitive)
    - name_t_X / name_c_X (true/complement with channel suffix, e.g., DQS0_t_A)
    - name_TA / name_CA (true/complement, no separator before channel char)
    - nameDP / nameDM, nameDPLUS / nameDMINUS (USB data lines)

    Returns (base_name, is_positive, style) or None if not a diff pair.
    style identifies the suffix convention ('_t', '_P', '-P', 'P', '+', 'DP') - nets
    only form a pair when both use the same convention, so e.g. /CLK+ does not
    pair with an unrelated /CLK_N net.
    """
    import re

    if not net_name:
        return None

    # KiCad auto-names a netless pin's net 'Net-(<ref>-<pin>)'. The trailing ')'
    # buries the polarity suffix (e.g. Net-(U12-USB_D+) ends in '+)'), so peel a
    # matching wrapper before applying the suffix rules (issue #91, bitaxe USB).
    is_auto_name = net_name.startswith('Net-(') and net_name.endswith(')')
    # Index of the '-' separating <ref> from <pin> in a peeled auto-name, which
    # is never a polarity separator: Net-(U1-P) / Net-(U1-N) are two pads of
    # one part, not a pair (#1456). -1 = none.
    ref_sep = -1
    if is_auto_name:
        net_name = net_name[5:-1]
        ref_sep = net_name.find('-')

    # In a 'Net-(<ref>-<pin path>)' auto-name the pin path encodes the chip's
    # internal signal path, e.g. 'U12-GPIO19/U1RTS/.../USB_D-'. The diff marker
    # lives in the final path segment, but the per-pin prefix differs between the
    # two halves (GPIO19 vs GPIO20), so the full path never pairs. Use the leaf
    # so USB_D+/USB_D- pair (issue #181). Only for auto-names: user-named
    # hierarchical nets like '/bank1/CLK_N' must keep their full path so they
    # don't pair across banks. KiCad escapes '/' in net names as '{slash}', so
    # split on either form. The part's reference stays in front of the leaf
    # ('U12-USB_D+'): the same pin names on a second chip (U13's USB_D+/USB_D-)
    # are that chip's own pair, never one half of U12's.
    if is_auto_name:
        path = net_name.replace('{slash}', '/')
        if '/' in path:
            ref = path.split('-', 1)[0]
            net_name = f"{ref}-{path.rsplit('/', 1)[-1]}"
            ref_sep = len(ref)

    # NOTE (issue #192): the DDR true/complement (_t_/_c_) rules are checked LAST,
    # AFTER the explicit polarity-suffix rules below (+/-, _P/_N, P/N, USB,
    # indexed). A `_t_`/`_c_` can appear mid-name as a section/channel letter
    # (e.g. TARGET_C_SENSE+), and a real polarity suffix must win over it -- else
    # the infix is misread as DDR complement and both halves key to different
    # bases with the same polarity, so the pair is silently dropped.

    # USB data lines: DPLUS / DMINUS (case-insensitive). The D is kept in the
    # base so the two halves pair. Reject a letter before the D (e.g. an
    # unrelated word ending in 'dplus') so this only fires on real USB names.
    dpm_match = re.match(r'^(.*?)D(PLUS|MINUS)$', net_name, re.IGNORECASE)
    if dpm_match and (not dpm_match.group(1) or not dpm_match.group(1)[-1].isalpha()):
        return (dpm_match.group(1) + 'D', dpm_match.group(2).upper() == 'PLUS', 'DP')

    # USB data lines: DP / DM / DN (case-insensitive, e.g. USB_DP / USB_DM,
    # USB_DP / USB_DN, D+ aliases). P is positive; M and N are negative (issue
    # #143: tigard names its USB pair /USB_DP + /USB_DN). Same letter-boundary
    # guard so words like 'LCDP' or 'SDN' don't match.
    dpm_match = re.match(r'^(.*?)D([PMN])$', net_name, re.IGNORECASE)
    if dpm_match and (not dpm_match.group(1) or not dpm_match.group(1)[-1].isalpha()):
        return (dpm_match.group(1) + 'D', dpm_match.group(2).upper() == 'P', 'DP')

    # Indexed P/N pair: name_P0/name_N0, name_P1/name_N1 (issue #143: daisho's
    # FE_CLK pairs CLK_P0/CLK_N0). Keep the trailing index in the base so each
    # index pairs only with its own twin, never across indices.
    idx_match = re.match(r'^(.+)_([PN])(\d+)$', net_name)
    if idx_match:
        base = idx_match.group(1) + '_X' + idx_match.group(3)
        return (base, idx_match.group(2) == 'P', '_P')

    # Try _P/_N suffix (most common for LVDS)
    if net_name.endswith('_P'):
        return (net_name[:-2], True, '_P')
    if net_name.endswith('_N'):
        return (net_name[:-2], False, '_P')

    # -P/-N and .P/.N, the _P/_N convention with another separator (#1456:
    # LVDS pairs named ADC_MISO-P / ADC_MISO-N).
    if (len(net_name) > 2 and net_name[-1] in 'PN' and net_name[-2] in '-.'
            and len(net_name) - 2 != ref_sep):
        return (net_name[:-2], net_name[-1] == 'P', net_name[-2] + 'P')

    # Try P/N suffix without underscore. Accept a digit, underscore, OR uppercase
    # letter before the final P/N so SerDes/PCIe names pair (issue #151: TXP/TXN,
    # SSRXP/SSRXN, REFCLKP/REFCLKN). A lowercase letter (e.g. WAKEn) is rejected,
    # and pairing still needs both siblings to exist, so stray names don't pair.
    if net_name.endswith('P') and len(net_name) > 1:
        if net_name[-2] in '0123456789_' or net_name[-2].isupper():
            return (net_name[:-1], True, 'P')
    if net_name.endswith('N') and len(net_name) > 1:
        if net_name[-2] in '0123456789_' or net_name[-2].isupper():
            return (net_name[:-1], False, 'P')

    # Try +/- suffix. Reject the KiCad 'Net-(<ref>-+)' / 'Net-(<ref>--)' form,
    # where the '+'/'-' is a 2-terminal passive's pad name (buzzers, etc.) sitting
    # right after the ref-pad '-' separator -- those are DC polarity terminals,
    # not a coupled signal pair (issue #181). A genuine pair is 'FOO+' / 'FOO-',
    # never 'FOO-+' / 'FOO--'.
    if net_name.endswith('+') and not net_name.endswith('-+'):
        return (net_name[:-1], True, '+')
    if net_name.endswith('-') and not net_name.endswith('--'):
        return (net_name[:-1], False, '+')

    # +/- with a suffix AFTER the sign, e.g. /D+_L and /D-_L (issue #290,
    # dilemma's split-keyboard USB pair). Only an underscore-led suffix
    # qualifies -- a bare mid-name '-' is ordinary hyphenation (3V3-MCU), not
    # polarity. Same passive-terminal guard as above ('BZ1--_L' must not pair).
    pm_match = re.match(r'^(.+?)([+-])(_[A-Za-z0-9_]*)$', net_name)
    if pm_match and pm_match.group(1)[-1] not in '+-':
        return (pm_match.group(1) + pm_match.group(3), pm_match.group(2) == '+', '+')

    # DDR true/complement, _t/_c -- checked LAST so a mid-name _t_/_c_ section
    # letter never shadows a real +/- or _P/_N pair (issue #192). Case-insensitive
    # (CK_t/CK_c, CK_T/CK_C). With an explicit channel separator: DQS0_t_A / DQS0_c_A
    tc_match = re.match(r'^(.+)_([tc])_(.+)$', net_name, re.IGNORECASE)
    if tc_match:
        base = tc_match.group(1) + '_X_' + tc_match.group(3)  # Keep suffix in base for pairing
        is_positive = tc_match.group(2).lower() == 't'
        return (base, is_positive, '_t')

    # No separator before the channel char: DQS0_TA / DQS0_CA, CK_T0 / CK_C0.
    # Requires a trailing char so plain CK_t / CK_c falls through to the next rule.
    tc_match = re.match(r'^(.+)_([tc])([A-Za-z0-9])$', net_name, re.IGNORECASE)
    if tc_match:
        base = tc_match.group(1) + '_X' + tc_match.group(3)  # Keep channel in base for pairing
        is_positive = tc_match.group(2).lower() == 't'
        return (base, is_positive, '_t')

    # Plain _t / _c suffix (DDR style, e.g., CK_t / CK_c), case-insensitive
    if net_name[-2:].lower() == '_t':
        return (net_name[:-2], True, '_t')
    if net_name[-2:].lower() == '_c':
        return (net_name[:-2], False, '_t')

    return None


def matches_diff_pair_patterns(net_name: str, base_name: str, patterns: List[str],
                               net_names=None, bases=None) -> bool:
    """
    Return True if any glob pattern selects this diff-pair half.

    Matches the pattern against the full net name, its leaf (the last
    '/'-separated segment), the diff-pair base name, and the base name's leaf.
    This lets a glob that only catches one half (e.g. '*_P') or an explicit
    base name (e.g. '/DVI_CK') select the whole pair, even for hierarchical
    (slash-separated) net names where '*_P' would otherwise miss the '_N'
    sibling and a leaf/base name would never equal the full path. (issue #120)

    A LITERAL with no path that is a net's own name, or a pair's own base, on
    the board -- `net_names` (board_net_names), `bases` (the pairs' bases) --
    names that net's or that base's pair alone (named_net): 'CLK_P', a global
    net, is not also /IO1/CLK_P's pair.
    """
    for pattern in patterns:
        one = named_net(pattern, net_names)
        if one is not None:
            if net_name == one:
                return True
            continue
        one = named_net(pattern, bases)
        if one is not None:
            if base_name == one:
                return True
            continue
        if any(fnmatch.fnmatchcase(candidate, pattern)
               for candidate in (net_name, net_name.rsplit('/', 1)[-1],
                                 base_name, base_name.rsplit('/', 1)[-1])):
            return True
    return False


def _leg_readings(name: str) -> List[Tuple[Tuple[str, ...], str]]:
    """Every way ``name`` reads as a pair's leg: [(its other tokens, 'P' or 'N')], for a P or an N that is a token
    of its own, or the last letter of one after a digit (``L5P``), anywhere in the name; or a + or a - at its end."""
    end = {'+': 'P', '-': 'N'}.get(name[-1:])
    toks = [t for t in re.split(r'[^A-Za-z0-9]+', name) if t]
    out = [(tuple(toks), end)] if end else []
    for i, t in enumerate(toks):
        u = t.upper()
        if u in ('P', 'N'):
            out.append((tuple(toks[:i] + toks[i + 1:]), u))
        elif len(u) > 1 and u[-1] in 'PN' and u[-2].isdigit():
            out.append((tuple(toks[:i] + [t[:-1]] + toks[i + 1:]), u[-1]))
    return out


def class_pairs(nets_of_class: Dict[str, Sequence[str]]) -> Dict[str, List[Tuple[str, str]]]:
    """THE DIFFERENTIAL PAIRS A PROJECT DECLARES BY NET CLASS: {class: [(P net, N net)]} for each class of
    ``nets_of_class`` {class: its nets' names} WHOSE NETS ARE ALL LEGS OF COUPLES, each with one mate in the class.

    A net name that carries its P or N inside (``IO_L10_P_35``: a bank's pin, its polarity one the chip can use or
    not) says nothing by itself: of 436 boards that have such couples outside such a class not one draws them as pairs,
    where a class holds nothing else the designer has said so, and its width and gap are the pair's. Mates are two
    names that differ in the polarity alone, or in one more word in one of them (``IO_L19_P_35`` and
    ``IO_L19_N_VREF_35``). A class with one net that has no mate, or more than one, declares none."""
    def within(a, b):
        it = iter(b)
        return all(t in it for t in a)
    out = {}
    for cls, names in nets_of_class.items():
        names = sorted(set(names))
        reads = {n: _leg_readings(n) for n in names}
        if len(names) < 2 or len(names) % 2 or not all(reads.values()):
            continue
        exact = defaultdict(set)
        for n in names:
            for toks, pol in reads[n]:
                exact[toks, pol].add(n)
        other = {'P': 'N', 'N': 'P'}
        mates, alone = {}, []
        for n in names:
            got = {(m, pol) for toks, pol in reads[n] for m in exact.get((toks, other[pol]), ()) if m != n}
            if len(got) == 1:
                mates[n] = next(iter(got))
            elif got:
                break
            else:
                alone.append(n)
        else:
            for n in alone:             # (one word more in one of the two: among those the plain reading leaves alone)
                got = {(m, pol) for toks, pol in reads[n] for m in alone if m != n for t2, p2 in reads[m]
                       if p2 != pol and abs(len(t2) - len(toks)) == 1 and (within(toks, t2) or within(t2, toks))}
                if len(got) != 1:
                    break
                mates[n] = next(iter(got))
        if len(mates) == len(names) and all(mates[m][0] == n for n, (m, _p) in mates.items()):
            out[cls] = sorted((n, m) for n, (m, pol) in mates.items() if pol == 'P')
    return out


def board_class_pairs(pcb_path: str, net_names: Iterable[str], design_rules=None) -> List[Dict]:
    """class_pairs of the board at ``pcb_path``, by its project's net classes: [{'p', 'n', 'class', 'width', 'gap'}],
    the width and the gap those the class gives a pair (``diff_pair_width``, else its track width; ``diff_pair_gap``;
    mm, None where it gives none). [] with no project or no class of pairs. The Default class declares nothing.

    ...AND THE PAIRS BY THEIR NAMES (extract_diff_pair_base) in a named class that holds other nets too -- a memory byte's
    strobe among its data --, where that class gives a pair a width and a gap of its own: neither what the Default class
    has nor the 0.2 / 0.25 mm KiCad fills in ({..., 'named': True})"""
    from list_nets import read_design_rules, resolve_net_class
    try:
        dr = design_rules if design_rules is not None else read_design_rules(pcb_path)
    except Exception:
        return []
    classes = (dr or {}).get('classes') or {}
    if not classes:
        return []
    by = defaultdict(list)
    for n in net_names:
        if n:
            by[resolve_net_class(n, dr)].append(n)
    by.pop('Default', None)
    out = []
    for cls, prs in sorted(class_pairs(by).items()):
        c = classes.get(cls) or {}
        num = lambda k: float(c[k]) if isinstance(c.get(k), (int, float)) and c[k] > 0 else None       # noqa: E731
        out += [{'p': p, 'n': n, 'class': cls, 'width': num('diff_pair_width') or num('track_width'), 'gap': num('diff_pair_gap')} for p, n in prs]
    had = {g['class'] for g in out}
    pair_of = lambda c: (c.get('diff_pair_width'), c.get('diff_pair_gap'))       # noqa: E731
    for cls, names in sorted(by.items()):
        w, g = pair_of(classes.get(cls) or {})
        if cls in had or not w or not g or (w, g) in ((0.2, 0.25), pair_of(classes.get('Default') or {})):
            continue
        legs = defaultdict(dict)
        for n in names:
            got = extract_diff_pair_base(n)
            if got:
                legs[got[0], got[2]][got[1]] = n
        out += [{'p': two[True], 'n': two[False], 'class': cls, 'width': float(w), 'gap': float(g), 'named': True}
                for _k, two in sorted(legs.items()) if len(two) == 2]
    return out


def find_differential_pairs(pcb_data: PCBData, patterns: List[str]) -> Dict[str, DiffPairNet]:
    """
    The differential pairs of the board (board_pairs.board_pairs) that match
    the given glob patterns.

    A pair is selected when *either* half matches the patterns (see
    matches_diff_pair_patterns), so '*_P', '*_N', or an explicit base name all
    pull in the complete pair.

    A couple of nets that is no pair for all its names (`board_pairs(..).none`:
    the poles of a supply) is selected only where a pattern IS the name of one
    of its nets or its base: whoever writes that wants the two laid as a pair.

    Args:
        pcb_data: PCB data with net information
        patterns: Glob patterns for nets to treat as diff pairs (e.g., '*lvds*')

    Returns:
        Dict mapping base_name to DiffPair with complete P/N pairs
    """
    from board_pairs import board_pairs
    its = board_pairs(pcb_data)
    ids: Dict[str, int] = {}
    for net_id, net in pcb_data.nets.items():
        if net.name and net_id:
            ids[net.name] = net_id
    # (a literal naming a net or a pair's base names that one: named_net)
    net_names = board_net_names(pcb_data)
    bases = {q.base for q in (*its.pairs, *its.none)}
    out: Dict[str, DiffPairNet] = {}
    for q in (*its.pairs, *(q for q in its.none if names_its_nets(q, patterns))):
        if any(matches_diff_pair_patterns(name, q.base, patterns, net_names, bases) for name in (q.p, q.n)):
            # (the suffix style tells two apart in the unlikely case that two conventions share a base name)
            name = q.base if q.base not in out else f"{q.base}({extract_diff_pair_base(q.p)[2]})"
            out[name] = DiffPairNet(base_name=q.base, p_net_id=ids[q.p], n_net_id=ids[q.n], p_net_name=q.p, n_net_name=q.n)
    return out


def names_its_nets(couple, patterns: Iterable[str]) -> bool:
    """whether one of PATTERNS is no glob but the name of a net of the COUPLE (a board_pairs.BoardPair), or its base, with its sheet's path or without"""
    given = {_GLOB_ESCAPE.sub(r'\1', p) for p in patterns}
    return any(name in given or name.rsplit('/', 1)[-1] in given for name in (couple.p, couple.n, couple.base))


def expand_pair_patterns(pcb_data: PCBData, patterns: List[str]) -> Tuple[List[str], List]:
    """(the nets that PATTERNS select for the pair step, the couples left out): expand_net_patterns's, less the two nets of each couple that is no pair for
    all its names (board_pairs) and that no pattern names itself"""
    from board_pairs import board_pairs
    names = expand_net_patterns(pcb_data, list(patterns))
    out = [q for q in board_pairs(pcb_data).none if {q.p, q.n} & set(names) and not names_its_nets(q, patterns)]
    lines = {name for q in out for name in (q.p, q.n)}
    return [name for name in names if name not in lines], out


def diff_pairs_selected(pcb_data: PCBData, patterns: List[str]) -> Dict[str, DiffPairNet]:
    """The complete pairs a route_diff.py --nets list PATTERNS selects, as
    route_diff selects them: the patterns expanded to the board's nets
    (expand_pair_patterns, which passes a pair's base name through), each net
    handed on as a literal (literal_net_pattern), and the pairs found from
    those (find_differential_pairs). So a literal that is one net's or one
    pair's own name selects that net's or that pair's alone (named_net). The
    GUI plan executor selects a step's pairs here, so both fronts take the
    same pairs."""
    import contextlib
    import io as _io
    with contextlib.redirect_stdout(_io.StringIO()):
        names, _none = expand_pair_patterns(pcb_data, list(patterns))
    return find_differential_pairs(pcb_data, [literal_net_pattern(n) for n in names])


#: The sign of a pair's positive line, and what its other line has in its place
_OTHER_SIGN = {'P': ('N', 'M'), '+': ('-',), 'PLUS': ('MINUS',)}
_SIGN = re.compile(r'PLUS|[P+]')


def _other_lines(name: str) -> Dict[str, Tuple[int, int]]:
    """{the name of a pair's other line, in capitals: (start, end) of the sign in
    the leaf of `name` that would make it the positive one}, for every sign there"""
    up = name.upper()
    return {up[:m.start()] + other + up[m.end():]: m.span()
            for m in _SIGN.finditer(up, up.rfind('/') + 1)
            for other in _OTHER_SIGN[m.group()]}


def _route_diff_pairs(p_name: str, n_name: str) -> bool:
    a, b = extract_diff_pair_base(p_name), extract_diff_pair_base(n_name)
    return bool(a and b and a[0] == b[0] and a[2] == b[2] and a[1] and not b[1])


def _kicad_pairs(p_name: str, n_name: str) -> bool:
    from design_rules import match_dp_suffix
    rv, comp, _base = match_dp_suffix(p_name)
    return rv > 0 and comp == n_name


def _token_to_end(name: str, start: int, end: int, token: str) -> Optional[str]:
    """`name` with its polarity token at [start, end) moved to the end of the
    leaf as `token`, behind the separator it had (else '_')"""
    head, tail = name[:start], name[end:]
    if head[-1:] in ('_', '-', '.'):
        sep, head = head[-1], head[:-1]
    elif tail[:1] in ('_', '-', '.'):
        sep, tail = tail[0], tail if head[-1:].isalnum() else tail[1:]
    else:
        sep = '_'
    rest = head + tail
    if not rest or rest.endswith('/'):
        return None
    return rest + sep + token


def _pair_rename(p: str, n: str, start: int, end: int, taken) -> Tuple[str, ...]:
    """Names for `p` and `n`, which differ in the sign p[start:end], that
    route_diff pairs and, if there are such, KiCad too; () where every one is
    `taken`. Tries each name's own token moved to the end, then KiCad's
    spelling of it (DP/DN, D+/D-, P/N: the last character must be P/N or +/-,
    case-sensitive)."""
    # USB's D goes with its sign (USB_DP_1 -> USB_1_DP), the D of a numbered
    # line does not (DP1 -> D1_P)
    head = p[:start - 1].upper()
    d_form = (p[:start][-1:].upper() == 'D' and (p[start] == '+' or not p[end:end + 1].isalnum())
              and (not head[-1:].isalnum() or head.endswith('USB')))
    p_span, n_span = ((start - d_form, stop) for stop in (end, end + len(n) - len(p)))
    own = (p[slice(*p_span)], n[slice(*n_span)])
    if d_form:
        kicad = ('D+', 'D-') if own[0] == 'D+' else ('DP', 'DN')
    else:
        kicad = ('P', 'N')
    found = []
    for tp, tn in (own, kicad):
        new_p = _token_to_end(p, *p_span, tp)
        new_n = _token_to_end(n, *n_span, tn)
        if not new_p or not new_n or {new_p, new_n} & (taken - {p, n}):
            continue
        if _route_diff_pairs(new_p, new_n):
            found.append((not _kicad_pairs(new_p, new_n), new_p, new_n))
    return min(found, key=lambda f: f[0])[1:] if found else ()


def near_miss_diff_pairs(pcb_data: PCBData) -> List[Dict]:
    """The pairs of a board that their names and their pins tell together, the
    names alone not (they follow no convention of `extract_diff_pair_base`):
    [{'p', 'n', 'at': (part, pin of p, pin of n), 'rename': {old: new}}], by
    name; 'rename' {} where no free name was found (`_pair_rename`).

    Two things have to say so. The names: they differ in one polarity sign and
    in nothing else ('/SSRXP1' / '/SSRXN1', 'USBDP' / 'USBDM'); KiCad's own
    name for a net is read without its frame and the pad's number
    ('Net-(J1-D+-PadA6)'). And the PINS, for names alone are wrong more often
    than right (comparator outputs, pull-ups, FPGA pins): the nets go to two
    pins of one part that are the two of a pair (`fast_nets.is_pair_pin`).
    A pair too short to be laid as one (`diff_pair_is_short`) is not named.
    """
    from fast_nets import is_pair_pin
    names = {i: net.name for i, net in pcb_data.nets.items()}
    taken, out = set(names.values()), {}

    def is_short(i, j):
        # (asked of a pair that all else says is one, a few boards in a hundred: it is the pair step's own module, and brings the router
        # and scipy into the process that asks, the autorouter's plan among them, which holds them through all its steps)
        from diff_pair_multipoint import diff_pair_is_short
        return diff_pair_is_short(pcb_data, i, j, 0, 0)
    bare = lambda name: re.sub(r'^Net-\((.*?)(-Pad\w+)?\)$', r'\1', name)                     # noqa: E731
    for ref in sorted(pcb_data.footprints):
        pins = defaultdict(set)         # {what pins are called, in capitals: their nets}
        for pad in pcb_data.footprints[ref].pads:
            if pad.pinfunction and pad.net_id in names and len(pcb_data.pads_by_net.get(pad.net_id, ())) > 1:
                # (KiCad 10 writes the pin's number behind it: D+_A6)
                pins[re.sub(rf'_{re.escape(pad.pad_number)}$', '', pad.pinfunction).upper()].add(pad.net_id)
        for pin in sorted(pins):
            for other, (start, end) in _other_lines(pin).items():
                if other not in pins or not is_pair_pin(pin, pin[:start] + pin[end:]):
                    continue
                for a, b in ((a, b) for a in sorted(pins[pin]) for b in sorted(pins[other])):
                    # (a net may go to the pin of the other sign: a swapped pair)
                    for i, j, at in ((a, b, (ref, pin, other)), (b, a, (ref, other, pin))):
                        p, n = bare(names[i]), bare(names[j])
                        span = _other_lines(p).get(n.upper())
                        if (not span or (i, j) in out or _route_diff_pairs(names[i], names[j])
                                or is_short(i, j)):
                            continue
                        new = _pair_rename(p, n, *span, taken)
                        out[i, j] = {'p': names[i], 'n': names[j], 'at': at,
                                     'rename': {old: to for old, to in zip((names[i], names[j]), new) if old != to}}
    return sorted(out.values(), key=lambda miss: (miss['p'], miss['n']))


def kicad_only_pairs(pcb_data: PCBData) -> List[Tuple[str, str]]:
    """[(P net, N net)] that KiCad's own router pairs by their names
    (`design_rules.match_dp_suffix`) and route_diff does not: a number right
    behind the sign ('GP12' / 'GN12', 'GPIO-P1' / 'GPIO-N1'). Nothing is said
    of whether they are pairs: of 128 on seven boards the designers drew 72 as
    such. Those that something else tells (`board_pairs`) are left out."""
    from board_pairs import board_pairs
    from design_rules import match_dp_suffix
    told = {q.p for q in board_pairs(pcb_data).pairs}
    names = {net.name for i, net in pcb_data.nets.items() if net.name and len(pcb_data.pads_by_net.get(i, ())) > 1}
    by_number = lambda name: [int(t) if t.isdigit() else t for t in re.split(r'([0-9]+)', name)]      # noqa: E731
    its = ((name, match_dp_suffix(name)[:2]) for name in sorted(names - told, key=by_number))
    return [(p, n) for p, (sign, n) in its if sign > 0 and n in names and not _route_diff_pairs(p, n)]


def near_miss_text(miss: Dict) -> str:
    """One near-miss pair in words: where it is, and the labels by which KiCad's own
    router would see it too (a sheet's path is no part of a label)"""
    ref, *pins = miss['at']
    text = f"{miss['p']} and {miss['n']} go to the pins {pins[0]} and {pins[1]} of {ref}"
    new = [miss['rename'].get(miss[k], miss[k]) for k in 'pn']
    if _kicad_pairs(miss['p'], miss['n']) or not _kicad_pairs(*new):
        return text
    labels = [name.rsplit('/', 1)[-1] for name in new]
    return f"{text}; KiCad's own router does not see that they are a pair: labelled {labels[0]} and {labels[1]} in the schematic it would"


def find_single_ended_nets(
    pcb_data: PCBData,
    patterns: List[str],
    exclude_net_ids: Set[int] = None
) -> List[Tuple[str, int]]:
    """
    Find all single-ended nets matching the given glob patterns.

    Args:
        pcb_data: PCB data with net information
        patterns: Glob patterns for nets (e.g., 'Net-(U2A-BE*)')
        exclude_net_ids: Net IDs to exclude (e.g., diff pair net IDs)

    Returns:
        List of (net_name, net_id) tuples for matching single-ended nets
    """
    if exclude_net_ids is None:
        exclude_net_ids = set()

    result = []
    for net_id, net in pcb_data.nets.items():
        net_name = net.name
        if not net_name or net_id == 0:
            continue

        # Skip excluded nets (e.g., diff pair nets)
        if net_id in exclude_net_ids:
            continue

        # Check if this net matches any pattern
        matched = any(fnmatch.fnmatchcase(net_name, pattern) for pattern in patterns)
        if matched:
            result.append((net_name, net_id))

    return result


def pad_landing_extent(size_x: float, size_y: float, shape: str,
                       rect_rotation: float, track_width: float):
    """Where on a pad's copper a track may LAND -- the router's own rule.

    Returns ``None`` when the router lands only at the pad centre (a pad
    tilted off-axis, or one too small to hold the track cross-section),
    else ``(half_x, half_y, round_outline)``: the pad's half-dims shrunk by
    track_width/2 so the whole track stays inside the copper, clipped to the
    inscribed ellipse when ``round_outline`` (circle and oval pads).

    ONE rule for two consumers: `single_ended_routing._free_on_pad_cells`
    (#479, the blocked-terminal seeding) and placement's rule-area keep-out
    channel (#1031), which must not accept a pose the router cannot land on.
    """
    if rect_rotation:
        return None
    half_x = (size_x or 0.0) / 2.0 - track_width / 2.0
    half_y = (size_y or 0.0) / 2.0 - track_width / 2.0
    if half_x <= 0 or half_y <= 0:
        return None
    return half_x, half_y, shape in ('circle', 'oval')


def expand_pad_layers(pad_layers: List[str], routing_layers: List[str]) -> List[str]:
    """
    Expand wildcard layer specifications to actual layer names.

    KiCad uses "*.Cu" to mean all copper layers for through-hole pads.
    This function expands such wildcards to the actual routing layers.

    Args:
        pad_layers: List of layer names from the pad (may include wildcards like "*.Cu")
        routing_layers: List of actual routing layer names (e.g., ["F.Cu", "In1.Cu", "B.Cu"])

    Returns:
        List of expanded layer names (no wildcards)
    """
    expanded = []
    for layer in pad_layers:
        if layer == "*.Cu":
            # Expand to all copper routing layers
            expanded.extend(routing_layers)
        elif layer in ("F&B.Cu", "F&B"):
            # KiCad's OTHER copper layer-set token: front and back only, never
            # the inners. It ends in ".Cu" but is not a layer, so the
            # `endswith` branch below used to pass it through VERBATIM -- and
            # "F&B.Cu" matches no real layer name, so every consumer scoping by
            # this silently gave such a pad NO copper layer at all: unroutable
            # to the router, invisible to the connectivity and clearance
            # scopes. The bare "F&B" spelling is accepted because
            # obstacle_map.py, plane_fill_model.py and pcb_modification.py all
            # already accept both for zone layer tokens.
            expanded.extend(["F.Cu", "B.Cu"])
        elif layer.endswith(".Cu"):
            # Regular copper layer
            expanded.append(layer)
        # Skip non-copper layers like "*.Mask", "*.Paste", etc.
    # Remove duplicates while preserving routing_layers order (deterministic)
    unique = set(expanded)
    layer_order = {layer: i for i, layer in enumerate(routing_layers)}
    # Tie-break on the layer NAME: every layer absent from routing_layers maps
    # to the same fallback rank, so they tied and fell back to `unique` order --
    # and `unique` is a set of STRINGS, whose order CPython randomizes per
    # process. Layer order feeds pad expansion and per-layer passes.
    return sorted(unique, key=lambda l: (layer_order.get(l, len(routing_layers)), l))


def pad_on_layer(pad, layer: str) -> bool:
    """True when PAD stands on copper LAYER as an obstacle: a drilled pad (a
    plated barrel, or an NPTH hole) on every layer, any other pad on the
    copper layers its `layers` names, the wildcards read as
    `expand_pad_layers` reads them (``*.Cu`` every layer, ``F&B.Cu`` front
    and back). Cheap enough for a per-pad, per-candidate loop."""
    if (getattr(pad, 'drill', 0) or 0) > 0:
        return True
    layers = getattr(pad, 'layers', None) or ()
    return (layer in layers or '*.Cu' in layers
            or (layer in ('F.Cu', 'B.Cu')
                and ('F&B.Cu' in layers or 'F&B' in layers)))


def get_all_unrouted_net_ids(pcb_data: PCBData) -> List[int]:
    """
    Net IDs the stub-proximity costs treat as still needing routing.

    What it returns today is EVERY net with 2+ pads (net 0 excluded):
    1. Nets with 2+ pads but no segments (completely unrouted)
    2. Nets whose segments form 2+ disconnected groups (via-aware; partial
       routing)
    3. Nets whose segments form ONE group -- whatever pads that group reaches.
       The test is `len(pads) > 1`, which the 2+ pad filter has already made
       true, and no pad coverage is checked, so a fully routed net lands here
       too. (Meant: a stub reaching some pads but not all.)

    Callers: route.py / route_diff.py, for the stub-proximity cost set only
    (route.py skips it under minimal_obstacle_cache).
    """
    unrouted_ids = set()

    # Group segments by net ID
    net_segments: Dict[int, List[Segment]] = {}
    for seg in pcb_data.segments:
        if seg.net_id not in net_segments:
            net_segments[seg.net_id] = []
        net_segments[seg.net_id].append(seg)
    # #545 F12: via-AWARE grouping (same fix as the 'Could not find pads for
    # both stub groups' site below): without vias= a route that changes
    # layers falls apart into per-layer fragments and a fully-routed net
    # reads as 'unrouted' here (ordering/proximity-avoidance impact only).
    net_vias_by_id: Dict[int, list] = {}
    for _v in pcb_data.vias:
        net_vias_by_id.setdefault(_v.net_id, []).append(_v)

    # Check each net with 2+ pads
    for net_id, pads in pcb_data.pads_by_net.items():
        if net_id == 0:  # Skip unassigned net
            continue
        if len(pads) < 2:  # Single-pad nets don't need routing
            continue

        segments = net_segments.get(net_id, [])
        if not segments:
            # No segments at all - completely unrouted
            unrouted_ids.add(net_id)
        else:
            # Check if segments form multiple disconnected groups
            groups = find_connected_groups(segments,
                                           vias=net_vias_by_id.get(net_id, []))
            if len(groups) >= 2:
                # Multiple disconnected stub groups = unrouted
                unrouted_ids.add(net_id)
            elif len(groups) == 1 and len(pads) > 1:
                # Only 1 segment group but multiple pads. Meant "stub connects to
                # some but not all", but no pad coverage is checked and
                # len(pads) > 1 always holds here, so every such net is added.
                unrouted_ids.add(net_id)

    return list(unrouted_ids)


def get_chip_pad_positions(pcb_data: PCBData, net_ids: List[int], min_pads: int = 4) -> List[Tuple[float, float, str]]:
    """Pad positions acting as PSEUDO-STUBS for proximity avoidance: pads of
    fine-pitch chip packages (BGA/QFN/QFP) whose net has NOT yet escaped the
    pad -- the future escape needs the surrounding space, so routing is
    discouraged near it.

    #585 item 8 added two gates. Both are ON by default (f785a7e's shipped
    behaviour) and independently disablable with =0. They were briefly defaulted
    OFF on a two-board 2x2 whose spread turned out comparable to its own noise;
    two corpus A/Bs then measured ON BETTER -- by 3 nets on 148 boards, and by 2
    on 129 boards with smoothing restored (7 boards better, 4 worse). They stay
    SEPARATE knobs because the two are wildly asymmetric in reach: on spartan6's
    final board the retire gate removes 95% of emitters (667 -> 33 pads) while
    the package gate removes a third (667 -> 448).

    - `KICAD_FINE_PITCH_PSEUDO_STUBS` (default ON) -- emit only for BGA/QFN/QFP. Introduced
      to stop 4-pad capacitors and dense connectors emitting fields, reasoning
      that "coarse pads need no escape protection". But the field protects
      ARRIVAL as much as escape, and without it nets could not REACH multi-pin
      headers: spartan6_6layer went 2 -> 7 incomplete nets across this commit,
      three of four casualties on 24-pin headers H1/H5/H7 (package 'OTHER'),
      and the same class took cubesat_backplane's /H2-* nets.

      Its stacking rationale is also weaker than it looks under the shipped
      default: composition is MAX (KICAD_PROXIMITY_SUM unset), so N overlapping
      fields cost the max, not the sum -- a connector cannot inflate cost by
      concentration unless an opt-in sum/zoned/softcap mode is selected.

    - `KICAD_PSEUDO_STUB_RETIRE` (default ON) -- drop the proxy once same-net copper reaches
      the pad, on the grounds that the real stub endpoint takes over as the
      proximity signal. Plausible, but it retires on ANY attachment: a header
      pad with one stub on it stops defending the corridor the REST of its
      route still needs.

    Kept as knobs rather than reverted because the trade is real and
    board-dependent: a "re-admit dense connectors" variant regressed glasgow
    while helping lpddr4 (#585 item 8). The likely missing piece is MAGNITUDE,
    not membership -- the radius is a flat STUB_PROXIMITY_RADIUS (2.0mm)
    whether the pad is a 0.5mm BGA ball or a 2.54mm header pin, so re-admitted
    headers got a BGA-sized keep-out. A pitch-scaled radius would settle it.

    Args:
        pcb_data: PCB data
        net_ids: List of unrouted net IDs to get chip pads for
        min_pads: Minimum pads for a footprint to be considered (default: 4)

    Returns:
        List of (x, y, layer) tuples for chip pad positions.
    """
    import env_knobs
    import numpy as _np
    from kicad_parser import detect_package_type

    net_id_set = set(net_ids)

    # Sorted for deterministic output order. Footprints never move during a
    # run, so the chip-ref list is board-static -- memoized per (min_pads,
    # gate) on pcb_data (2026-08-14 profiling: this function was 95s of the
    # orangecrab step, called 1,464x with a full package-detect + segment
    # scan and a 570M-iteration retire genexpr each time).
    _fine_only = env_knobs.FINE_PITCH_PSEUDO_STUBS
    _refs_memo = getattr(pcb_data, '_chip_refs_memo', None)
    if _refs_memo is None:
        _refs_memo = pcb_data._chip_refs_memo = {}
    _rk = (min_pads, _fine_only)
    chip_refs = _refs_memo.get(_rk)
    if chip_refs is None:
        chip_refs = _refs_memo[_rk] = sorted(
            ref for ref, footprint in pcb_data.footprints.items()
            if footprint.pads and len(footprint.pads) >= min_pads
            and (not _fine_only
                 or detect_package_type(footprint) in ('BGA', 'QFN', 'QFP')))

    if not chip_refs:
        return []

    # Same-net attachment points for the "already escaped" test: segment
    # endpoints and via centers. Rebuilt once per COPPER EPOCH (the
    # add/remove_route choke-point counter) for ALL nets as float64 arrays;
    # per-call subsets just index the dict. The vectorized retire test below
    # runs the same float64 ops elementwise, so decisions are bit-identical
    # to the scalar genexpr it replaces.
    # Only the chip parts' nets are ever looked up below, so only their
    # copper is read: the segments are picked by net at C speed and walked in
    # list order, each net's points in the order the whole-board walk gave.
    _epoch = getattr(pcb_data, '_copper_epoch', 0)
    _apm = getattr(pcb_data, '_attach_pts_memo', None)
    if _apm is None or _apm[0] != (_epoch, _rk):
        _chip_nets = {pad.net_id for ref in chip_refs
                      for pad in pcb_data.footprints[ref].pads}
        _raw: dict = {}
        _segs = pcb_data.segments
        try:
            from operator import attrgetter as _ag
            _nid = _np.fromiter(map(_ag('net_id'), _segs), dtype=_np.int64,
                                count=len(_segs))
            _want = _np.fromiter((n for n in _chip_nets if isinstance(n, int)),
                                 dtype=_np.int64)
            _pick = [_segs[i] for i in
                     _np.flatnonzero(_np.isin(_nid, _want)).tolist()]
            if len(_want) != len(_chip_nets):
                raise TypeError('a non-integer net id')
        except (AttributeError, TypeError, ValueError, OverflowError):
            _pick = [s for s in _segs if s.net_id in _chip_nets]
        for seg in _pick:
            _raw.setdefault(seg.net_id, []).append((seg.start_x, seg.start_y))
            _raw[seg.net_id].append((seg.end_x, seg.end_y))
        for via in pcb_data.vias:
            if via.net_id in _chip_nets:
                _raw.setdefault(via.net_id, []).append((via.x, via.y))
        _apm = pcb_data._attach_pts_memo = (
            (_epoch, _rk),
            {nid: _np.array(pts, dtype=_np.float64)
             for nid, pts in _raw.items()})
    attach_points = _apm[1]

    chip_pads = []
    for ref in chip_refs:
        footprint = pcb_data.footprints[ref]
        for pad in footprint.pads:
            # Only include pads for nets we're tracking
            if pad.net_id not in net_id_set:
                continue
            # Use first copper layer from pad's layers
            pad_layer = None
            for layer in pad.layers:
                if layer.endswith('.Cu') and not layer.startswith('*'):
                    pad_layer = layer
                    break
            if not pad_layer:
                continue
            # Skip pads that already have an escape (stub end / via in reach)
            pts = (attach_points.get(pad.net_id)
                   if env_knobs.PSEUDO_STUB_RETIRE else None)
            if pts is not None and len(pts):
                reach = max(pad.size_x, pad.size_y) / 2.0 + 0.05
                reach_sq = reach * reach
                px, py = pad.global_x, pad.global_y
                dx = pts[:, 0] - px
                dy = pts[:, 1] - py
                if bool((dx * dx + dy * dy <= reach_sq).any()):
                    continue
            chip_pads.append((pad.global_x, pad.global_y, pad_layer))

    return chip_pads


def find_pad_nearest_to_position(pcb_data: PCBData, net_id: int, x: float, y: float) -> Optional[Pad]:
    """Find the pad for a given net that is nearest to the specified position."""
    pads = pcb_data.pads_by_net.get(net_id, [])
    if not pads:
        return None

    best_pad = None
    best_dist = float('inf')
    for pad in pads:
        dist = (pad.global_x - x) ** 2 + (pad.global_y - y) ** 2
        if dist < best_dist:
            best_dist = dist
            best_pad = pad

    return best_pad


def find_containing_or_nearest_bga_zone(
    point: Tuple[float, float],
    bga_zones: List[Tuple[float, float, float, float]]
) -> Optional[Tuple[float, float, float, float]]:
    """
    Find the BGA zone containing a point, or the nearest zone if outside all zones.

    Args:
        point: (x, y) position
        bga_zones: List of (min_x, min_y, max_x, max_y) BGA exclusion zones

    Returns:
        The containing/nearest BGA zone, or None if no zones provided
    """
    if not bga_zones:
        return None

    x, y = point

    # First check if inside any zone
    for zone in bga_zones:
        min_x, min_y, max_x, max_y = zone[:4]
        if min_x <= x <= max_x and min_y <= y <= max_y:
            return zone

    # Not inside any zone - find nearest
    best_zone = None
    best_dist = float('inf')

    for zone in bga_zones:
        min_x, min_y, max_x, max_y = zone[:4]
        # Distance to bounding box
        dx = max(min_x - x, 0, x - max_x)
        dy = max(min_y - y, 0, y - max_y)
        dist = math.sqrt(dx * dx + dy * dy)

        if dist < best_dist:
            best_dist = dist
            best_zone = zone

    return best_zone


def compute_routing_aware_distance(
    target_free_end: Tuple[float, float],
    source_chip_center: Tuple[float, float],
    bga_zone: Tuple[float, float, float, float]
) -> float:
    """
    Compute the shortest path distance from target stub free end to source chip center,
    routing around the BGA zone (not through it).

    The algorithm:
    1. Determine which edge of the BGA the target stub is on/near
    2. Compute two candidate paths: around each corner of the BGA edge
    3. Return the shorter path distance

    Args:
        target_free_end: (x, y) position of target stub free end
        source_chip_center: (x, y) position of source chip center
        bga_zone: (min_x, min_y, max_x, max_y) BGA exclusion zone

    Returns:
        Routing-aware distance in mm
    """
    tx, ty = target_free_end
    sx, sy = source_chip_center
    min_x, min_y, max_x, max_y = bga_zone[:4]

    def point_distance(p1: Tuple[float, float], p2: Tuple[float, float]) -> float:
        return math.sqrt((p2[0] - p1[0])**2 + (p2[1] - p1[1])**2)

    # Get BGA corners
    corners = {
        'top_left': (min_x, min_y),
        'top_right': (max_x, min_y),
        'bottom_left': (min_x, max_y),
        'bottom_right': (max_x, max_y)
    }

    # Determine which edge the target stub is on/nearest to
    dist_to_left = abs(tx - min_x)
    dist_to_right = abs(tx - max_x)
    dist_to_top = abs(ty - min_y)
    dist_to_bottom = abs(ty - max_y)

    min_dist = min(dist_to_left, dist_to_right, dist_to_top, dist_to_bottom)

    # Determine candidate corners based on stub edge position
    if min_dist == dist_to_top:
        # Stub on top edge - can go around top-left or top-right corner
        corner1, corner2 = corners['top_left'], corners['top_right']
    elif min_dist == dist_to_bottom:
        # Stub on bottom edge
        corner1, corner2 = corners['bottom_left'], corners['bottom_right']
    elif min_dist == dist_to_left:
        # Stub on left edge
        corner1, corner2 = corners['top_left'], corners['bottom_left']
    else:  # dist_to_right
        # Stub on right edge
        corner1, corner2 = corners['top_right'], corners['bottom_right']

    # Path 1: target -> corner1 -> source
    dist1 = point_distance(target_free_end, corner1) + point_distance(corner1, source_chip_center)

    # Path 2: target -> corner2 -> source
    dist2 = point_distance(target_free_end, corner2) + point_distance(corner2, source_chip_center)

    return min(dist1, dist2)


def get_unit_routing_info(
    pcb_data: PCBData,
    unit_net_ids: List[int]
) -> Optional[Tuple[Tuple[float, float], Tuple[float, float]]]:
    """
    Get target stub free end and source chip center for a routing unit.

    For diff pairs, averages the P and N positions.

    Args:
        pcb_data: PCB data
        unit_net_ids: List of net IDs (1 for single net, 2 for diff pair)

    Returns:
        (target_free_end, source_chip_center) or None if not determinable
    """
    target_free_ends = []
    source_chip_centers = []

    for net_id in unit_net_ids:
        net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
        net_pads = pcb_data.pads_by_net.get(net_id, [])

        if len(net_segments) < 2:
            continue

        # Via-AWARE grouping: without vias= a route that changes layers
        # falls apart into per-layer fragments, and a fully-routed coupled
        # net then warns "Could not find pads for both stub groups" and
        # loses its MPS unit info (ordering-only impact, but noisy and
        # wrong). Same call shape as get_net_endpoints Case 1.
        net_vias = [v for v in pcb_data.vias if v.net_id == net_id]
        groups = find_connected_groups(net_segments, vias=net_vias)
        if len(groups) < 2:
            continue

        # Find which pad connects to each stub group
        def get_group_pad(group_segs):
            """Find the pad connected to this stub group."""
            group_points = set()
            for seg in group_segs:
                group_points.add(pos_key(seg.start_x, seg.start_y))
                group_points.add(pos_key(seg.end_x, seg.end_y))
            for pad in net_pads:
                pad_pos = pos_key(pad.global_x, pad.global_y)
                for gp in group_points:
                    if abs(pad_pos[0] - gp[0]) < 0.05 and abs(pad_pos[1] - gp[1]) < 0.05:
                        return pad
            return None

        # Get pad for each group.
        #
        # groups[:2] took whichever two groups owned the earliest segments in
        # the board -- and the GUI and CLI hold identical copper in different
        # order. Rank by COPPER first (more segments, then more length, geometry
        # last) so "the two main stub groups" is a property of the net, not of
        # the file. Same rule as the source/target ranking in
        # connectivity.get_net_endpoints.
        def _grp_rank(g):
            total = 0.0
            anchor = None
            for _s in g:
                total += math.hypot(_s.end_x - _s.start_x, _s.end_y - _s.start_y)
                a = (min((_s.start_x, _s.start_y), (_s.end_x, _s.end_y)),
                     max((_s.start_x, _s.start_y), (_s.end_x, _s.end_y)), _s.layer)
                if anchor is None or a < anchor:
                    anchor = a
            return (-len(g), -total, anchor)

        group_pads = []
        for group in sorted(groups, key=_grp_rank)[:2]:
            pad = get_group_pad(group)
            if pad:
                group_pads.append((pad.component_ref, group, pad))

        if len(group_pads) < 2:
            net_name = pcb_data.nets[net_id].name if net_id in pcb_data.nets else f"Net {net_id}"
            print(f"WARNING: Could not find pads for both stub groups in {net_name} (found {len(group_pads)} pads)")
            continue

        # Sort by component_ref alphabetically for consistent source/target assignment
        # First component (alphabetically) = source, second = target
        # Tie-break beyond component_ref: both stubs of a net frequently land on
        # the SAME component, so the alphabetical sort tied and fell back to the
        # order the groups were discovered in -- board order again. Add the pad
        # number and position so source/target assignment is geometric.
        group_pads.sort(key=lambda x: (x[0], str(x[2].pad_number),
                                       x[2].global_x, x[2].global_y))
        source_segs = group_pads[0][1]
        target_segs = group_pads[1][1]
        source_pad = group_pads[0][2]

        # Get target stub free end (or pad position if no stub free end)
        target_free = find_stub_free_ends(target_segs, net_pads)
        if target_free:
            target_free_ends.append((target_free[0][0], target_free[0][1]))
        else:
            # Use the target pad position as fallback
            target_pad = group_pads[1][2]  # target pad from earlier
            target_free_ends.append((target_pad.global_x, target_pad.global_y))

        # Get source stub free end (or pad position if no stub free end)
        source_free = find_stub_free_ends(source_segs, net_pads)
        if source_free:
            source_chip_centers.append((source_free[0][0], source_free[0][1]))
        else:
            # Use the source pad position as fallback
            source_pad = group_pads[0][2]  # source pad from earlier
            source_chip_centers.append((source_pad.global_x, source_pad.global_y))

    if not target_free_ends or not source_chip_centers:
        return None

    # Average for diff pairs
    avg_target = (
        sum(p[0] for p in target_free_ends) / len(target_free_ends),
        sum(p[1] for p in target_free_ends) / len(target_free_ends)
    )
    avg_source = (
        sum(p[0] for p in source_chip_centers) / len(source_chip_centers),
        sum(p[1] for p in source_chip_centers) / len(source_chip_centers)
    )

    return (avg_target, avg_source)


def _build_mps_unit_mappings(
    pcb_data: PCBData,
    net_ids: List[int],
    diff_pairs: Dict
) -> Tuple[Dict[int, int], Dict[int, List[int]], Dict[int, str], List[int]]:
    """
    Build mapping from net_id to unit_id for MPS ordering.

    Diff pair P/N nets are grouped into a single unit.

    Returns:
        Tuple of (net_to_unit, unit_to_nets, unit_names, unit_ids)
    """
    net_to_unit = {}  # net_id -> unit_id
    unit_to_nets = {}  # unit_id -> [net_ids]
    unit_names = {}  # unit_id -> display name

    if diff_pairs:
        for pair_name, pair in diff_pairs.items():
            if pair.p_net_id in net_ids or pair.n_net_id in net_ids:
                # Use P net ID as the canonical unit ID
                unit_id = pair.p_net_id
                net_to_unit[pair.p_net_id] = unit_id
                net_to_unit[pair.n_net_id] = unit_id
                unit_to_nets[unit_id] = [pair.p_net_id, pair.n_net_id]
                unit_names[unit_id] = pair_name

    # Add single nets (not part of any diff pair)
    for net_id in net_ids:
        if net_id not in net_to_unit:
            net_to_unit[net_id] = net_id
            unit_to_nets[net_id] = [net_id]
            unit_names[net_id] = pcb_data.nets[net_id].name if net_id in pcb_data.nets else f"Net {net_id}"

    # Get unique unit IDs from the net_ids list
    unit_ids = []
    seen_units = set()
    for net_id in net_ids:
        unit_id = net_to_unit.get(net_id, net_id)
        if unit_id not in seen_units:
            seen_units.add(unit_id)
            unit_ids.append(unit_id)

    return net_to_unit, unit_to_nets, unit_names, unit_ids


def _compute_mps_unit_endpoints(
    pcb_data: PCBData,
    unit_ids: List[int],
    unit_to_nets: Dict[int, List[int]]
) -> Dict[int, List[Tuple[float, float]]]:
    """
    Compute routing endpoints for each unit.

    For diff pairs, averages P and N endpoints.

    Returns:
        Dict mapping unit_id to [source_endpoint, target_endpoint]
    """
    unit_endpoints = {}
    for unit_id in unit_ids:
        unit_net_ids = unit_to_nets.get(unit_id, [unit_id])

        if len(unit_net_ids) == 2:
            # Diff pair: combine P and N endpoints
            p_endpoints = get_net_routing_endpoints(pcb_data, unit_net_ids[0])
            n_endpoints = get_net_routing_endpoints(pcb_data, unit_net_ids[1])
            if len(p_endpoints) >= 2 and len(n_endpoints) >= 2:
                src = ((p_endpoints[0][0] + n_endpoints[0][0]) / 2,
                       (p_endpoints[0][1] + n_endpoints[0][1]) / 2)
                tgt = ((p_endpoints[1][0] + n_endpoints[1][0]) / 2,
                       (p_endpoints[1][1] + n_endpoints[1][1]) / 2)
                unit_endpoints[unit_id] = [src, tgt]
        else:
            # Single net
            endpoints = get_net_routing_endpoints(pcb_data, unit_id)
            if len(endpoints) >= 2:
                unit_endpoints[unit_id] = endpoints[:2]

    return unit_endpoints


def _compute_mps_center(
    unit_endpoints: Dict[int, List[Tuple[float, float]]],
    center: Tuple[float, float] = None
) -> Tuple[float, float]:
    """Compute center point for angular projection if not provided."""
    if center is not None:
        return center

    all_points = []
    for endpoints in unit_endpoints.values():
        all_points.extend(endpoints)
    if all_points:
        return (
            sum(p[0] for p in all_points) / len(all_points),
            sum(p[1] for p in all_points) / len(all_points)
        )
    return (0, 0)


def _compute_mps_unit_layers(
    pcb_data: PCBData,
    unit_ids: List[int],
    unit_to_nets: Dict[int, List[int]]
) -> Dict[int, Tuple[Set[str], Set[str]]]:
    """
    Build layer information for each unit from stub segments.

    Returns:
        Dict mapping unit_id to (source_layers, target_layers)
    """
    unit_layers = {}
    for unit_id in unit_ids:
        unit_net_ids = unit_to_nets.get(unit_id, [unit_id])
        src_layers = set()
        tgt_layers = set()

        for net_id in unit_net_ids:
            net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
            if net_segments:
                # #545 F12: via-aware grouping (a layer-changing stub is ONE
                # group, not per-layer fragments), and rank the two main
                # groups by COPPER like every other consumer -- [0]/[1] in
                # board order differs between the GUI and CLI fronts.
                _nv = [v for v in pcb_data.vias if v.net_id == net_id]
                stub_groups = find_connected_groups(net_segments, vias=_nv)
                if len(stub_groups) >= 2:
                    def _sg_rank(g):
                        total = 0.0
                        anchor = None
                        for _s in g:
                            total += math.hypot(_s.end_x - _s.start_x,
                                                _s.end_y - _s.start_y)
                            a = (min((_s.start_x, _s.start_y),
                                     (_s.end_x, _s.end_y)),
                                 max((_s.start_x, _s.start_y),
                                     (_s.end_x, _s.end_y)), _s.layer)
                            if anchor is None or a < anchor:
                                anchor = a
                        return (-len(g), -total, anchor)
                    stub_groups = sorted(stub_groups, key=_sg_rank)
                    for seg in stub_groups[0]:
                        src_layers.add(seg.layer)
                    for seg in stub_groups[1]:
                        tgt_layers.add(seg.layer)

        # If no stub layers found, use pad layers as fallback
        if not src_layers and not tgt_layers:
            for net_id in unit_net_ids:
                net_pads = pcb_data.pads_by_net.get(net_id, [])
                for pad in net_pads:
                    for layer in pad.layers:
                        if layer.endswith('.Cu') and not layer.startswith('*'):
                            src_layers.add(layer)
                            tgt_layers.add(layer)

        unit_layers[unit_id] = (src_layers, tgt_layers)

    return unit_layers


def _compute_mps_unit_distances(
    pcb_data: PCBData,
    unit_list: List[int],
    unit_to_nets: Dict[int, List[int]],
    unit_endpoints: Dict[int, List[Tuple[float, float]]],
    bga_exclusion_zones: List[Tuple[float, float, float, float]]
) -> Dict[int, float]:
    """
    Compute routing-aware distances for each unit.

    Used as secondary ordering: shorter routes first within same conflict count.

    Returns:
        Dict mapping unit_id to distance
    """
    unit_distances = {}
    for unit_id in unit_list:
        unit_net_ids = unit_to_nets.get(unit_id, [unit_id])
        routing_info = get_unit_routing_info(pcb_data, unit_net_ids)

        if routing_info and bga_exclusion_zones:
            target_free_end, source_chip_center = routing_info
            bga_zone = find_containing_or_nearest_bga_zone(target_free_end, bga_exclusion_zones)

            if bga_zone:
                unit_distances[unit_id] = compute_routing_aware_distance(
                    target_free_end, source_chip_center, bga_zone
                )
            else:
                dx = source_chip_center[0] - target_free_end[0]
                dy = source_chip_center[1] - target_free_end[1]
                unit_distances[unit_id] = math.sqrt(dx * dx + dy * dy)
        else:
            if unit_id in unit_endpoints:
                endpoints = unit_endpoints[unit_id]
                dx = endpoints[1][0] - endpoints[0][0]
                dy = endpoints[1][1] - endpoints[0][1]
                unit_distances[unit_id] = math.sqrt(dx * dx + dy * dy)
            else:
                unit_distances[unit_id] = float('inf')

    return unit_distances


def _greedy_order_mps_units(
    unit_list: List[int],
    conflicts: Dict[int, Set[int]],
    unit_distances: Dict[int, float],
    unit_names: Dict[int, str],
    reverse_rounds: bool
) -> Tuple[List[int], Dict[int, int], int]:
    """
    Order units using greedy algorithm: pick unit with fewest conflicts.

    Returns:
        Tuple of (ordered_units, round_assignments, num_rounds)
    """
    all_rounds = []
    round_assignments = {}
    remaining = set(unit_list)
    round_num = 0

    while remaining:
        round_num += 1
        round_winners = []
        round_losers = set()

        round_remaining = set(remaining)
        while round_remaining:
            best_unit = min(
                round_remaining,
                key=lambda uid: (len(conflicts[uid] & round_remaining), unit_distances.get(uid, 0), uid)
            )

            round_winners.append(best_unit)
            round_remaining.discard(best_unit)
            round_assignments[best_unit] = round_num

            for loser in conflicts[best_unit] & round_remaining:
                round_losers.add(loser)
                round_remaining.discard(loser)

        all_rounds.append((round_winners, round_num))
        remaining = round_losers

    if reverse_rounds:
        all_rounds = list(reversed(all_rounds))
        print("MPS: Reversing round order (routing most-conflicting groups first)")

    # Build ordered list, sort each round by distance
    ordered_units = []
    for round_winners, orig_round_num in all_rounds:
        # Tie-break on uid: sorting by distance alone is STABLE, so units at
        # equal distance kept round_winners order. That order is itself
        # deterministic, but any upstream wobble in a float distance flips
        # neighbouring units and reorders the whole round -- and routing order
        # is board-wide. uid is a stable identity, so equal-distance units now
        # have one canonical order on both fronts.
        sorted_winners = sorted(round_winners,
                                key=lambda uid: (unit_distances.get(uid, 0), uid))
        ordered_units.extend(sorted_winners)
        if sorted_winners:
            winner_names = [unit_names.get(uid, f"Net {uid}") for uid in sorted_winners]
            names_str = ", ".join(winner_names)
            print(f"MPS Round {orig_round_num}: {len(sorted_winners)} units: {names_str}")

    return ordered_units, round_assignments, round_num


def compute_mps_net_ordering(pcb_data: PCBData, net_ids: List[int],
                              center: Tuple[float, float] = None,
                              diff_pairs: Dict = None,
                              use_boundary_ordering: bool = True,
                              bga_exclusion_zones: List[Tuple[float, float, float, float]] = None,
                              reverse_rounds: bool = False,
                              crossing_layer_check: bool = True,
                              return_extended_info: bool = False,
                              use_segment_intersection: bool = None) -> Union[List[int], MPSResult]:
    """
    Compute optimal net routing order using Maximum Planar Subset (MPS) algorithm.

    The MPS approach identifies crossing conflicts between nets and orders them
    so that non-conflicting nets are routed first. This reduces routing failures
    caused by earlier routes blocking later ones.

    Algorithm:
    1. For each net, find its two stub endpoint centroids
    2. Project all endpoints onto a circular boundary centered on the routing region
    3. Assign each endpoint an angular position on the boundary
    4. Detect crossing conflicts: nets A and B cross if their endpoints alternate
       on the boundary (A1, B1, A2, B2 or B1, A1, B2, A2 ordering)
    5. Build a conflict graph where edges connect crossing nets
    6. Use greedy algorithm: repeatedly select net with fewest active conflicts,
       add to result, and remove its neighbors from consideration for this round
    7. Continue until all nets are ordered (multiple rounds/layers)

    Args:
        pcb_data: PCB data with segments
        net_ids: List of net IDs to order
        center: Optional center point for angular projection (auto-computed if None)
        diff_pairs: Optional dict of pair_name -> DiffPair. If provided, P and N nets
                    of each pair are treated as a single routing unit.
        use_boundary_ordering: If True, use chip boundary unrolling for crossing detection.
                              This respects the physical constraint that routes can't go
                              through BGA chips. Default is False (use angular projection).
        return_extended_info: If True, return MPSResult with conflict and layer info
                             instead of just ordered IDs. Used for MPS-aware layer swaps.
        use_segment_intersection: If True, use MST segment intersection for crossing detection.
                                 If None (default), auto-detect: use segment intersection when
                                 no net endpoints are on chips.

    Returns:
        If return_extended_info=False: Ordered list of net IDs, with least-conflicting nets first
        If return_extended_info=True: MPSResult with full conflict/layer/round info
    """
    # Step 1: Build unit mappings (group diff pair P/N nets)
    net_to_unit, unit_to_nets, unit_names, unit_ids = _build_mps_unit_mappings(
        pcb_data, net_ids, diff_pairs
    )

    # Step 2: Get routing endpoints for each unit
    unit_endpoints = _compute_mps_unit_endpoints(pcb_data, unit_ids, unit_to_nets)

    if not unit_endpoints:
        print("MPS: No units with valid routing endpoints found")
        return list(net_ids)

    # Step 3: Compute center if not provided
    center = _compute_mps_center(unit_endpoints, center)

    # Step 4: Compute positions for crossing detection
    # Methods: boundary ordering (BGA), segment intersection (non-BGA), or angular (fallback)
    unit_boundary_info = {}  # unit_id -> (src_pos, tgt_pos, src_chip, tgt_chip) or None
    unit_angles = {}  # unit_id -> (angle1, angle2)
    unit_mst_segments = {}  # unit_id -> list of (p1, p2) segments

    # Build MST segments for each unit (used for segment intersection method)
    for unit_id in unit_ids:
        unit_net_ids = unit_to_nets.get(unit_id, [unit_id])
        all_segments = []
        for net_id in unit_net_ids:
            all_segments.extend(get_net_mst_segments(pcb_data, net_id))
        if all_segments:
            unit_mst_segments[unit_id] = all_segments

    if use_boundary_ordering:
        # Use chip boundary ordering - respects physical constraint that routes can't go through chips
        chips = build_chip_list(pcb_data)

        for unit_id, endpoints in unit_endpoints.items():
            src_chip = identify_chip_for_point(endpoints[0], chips)
            tgt_chip = identify_chip_for_point(endpoints[1], chips)

            if src_chip and tgt_chip and src_chip != tgt_chip:
                # Normalize source/target by component reference (alphabetically)
                if src_chip.reference > tgt_chip.reference:
                    endpoints = [endpoints[1], endpoints[0]]
                    src_chip, tgt_chip = tgt_chip, src_chip
                    unit_endpoints[unit_id] = endpoints

                src_far, tgt_far = compute_far_side(src_chip, tgt_chip)
                src_pos = compute_boundary_position(src_chip, endpoints[0], src_far, clockwise=True)
                tgt_pos = compute_boundary_position(tgt_chip, endpoints[1], tgt_far, clockwise=False)
                unit_boundary_info[unit_id] = (src_pos, tgt_pos, src_chip, tgt_chip)

    # Auto-detect segment intersection mode if not specified
    if use_segment_intersection is None:
        any_in_bga = False
        if bga_exclusion_zones:
            for unit_id, endpoints in unit_endpoints.items():
                for ep in endpoints:
                    for zone in bga_exclusion_zones:
                        min_x, min_y, max_x, max_y = zone[:4]
                        if min_x <= ep[0] <= max_x and min_y <= ep[1] <= max_y:
                            any_in_bga = True
                            break
                    if any_in_bga:
                        break
                if any_in_bga:
                    break

        use_segment_intersection = not any_in_bga and len(unit_mst_segments) > 0
        if use_segment_intersection:
            print("MPS: Using segment intersection method (no nets on BGA chips)")

    # Compute angular positions (fallback method)
    def angle_from_center(point: Tuple[float, float]) -> float:
        dx = point[0] - center[0]
        dy = point[1] - center[1]
        ang = math.atan2(dy, dx)
        if ang < 0:
            ang += 2 * math.pi
        return ang

    for unit_id, endpoints in unit_endpoints.items():
        if not use_boundary_ordering or unit_boundary_info.get(unit_id) is None:
            a1 = angle_from_center(endpoints[0])
            a2 = angle_from_center(endpoints[1])
            if a1 > a2:
                a1, a2 = a2, a1
            unit_angles[unit_id] = (a1, a2)

    # Step 5: Build layer information for each unit
    unit_layers = _compute_mps_unit_layers(pcb_data, unit_ids, unit_to_nets)

    # Step 6: Detect crossing conflicts
    def units_cross_geometric(unit_a: int, unit_b: int) -> bool:
        """Check if two units have crossing paths (geometric only, ignores layers)."""
        # Use segment intersection method if enabled (takes priority)
        if use_segment_intersection:
            segs_a = unit_mst_segments.get(unit_a, [])
            segs_b = unit_mst_segments.get(unit_b, [])
            # Check if any segment from A crosses any segment from B
            for seg_a in segs_a:
                for seg_b in segs_b:
                    if segments_intersect(seg_a[0], seg_a[1], seg_b[0], seg_b[1]):
                        return True
            return False

        # Use boundary ordering for BGA chips
        info_a = unit_boundary_info.get(unit_a)
        info_b = unit_boundary_info.get(unit_b)
        if use_boundary_ordering and info_a is not None and info_b is not None:
            # Only compare if same chip pair
            if (info_a[2], info_a[3]) != (info_b[2], info_b[3]):
                return False  # Different chip pairs, can't directly cross
            # Check boundary order inversion
            return crossings_from_boundary_order(info_a[0], info_a[1], info_b[0], info_b[1])

        # Use angular method (default or fallback)
        if unit_a in unit_angles and unit_b in unit_angles:
            a1, a2 = unit_angles[unit_a]
            b1, b2 = unit_angles[unit_b]
            return (a1 < b1 < a2 < b2) or (b1 < a1 < b2 < a2)

        return False

    def units_share_layer(unit_a: int, unit_b: int) -> bool:
        """Check if two units share at least one layer.

        If either unit has no layer info (no stubs/unrouted), assume they could
        share any layer and return True.
        """
        a_src, a_tgt = unit_layers.get(unit_a, (set(), set()))
        b_src, b_tgt = unit_layers.get(unit_b, (set(), set()))
        a_all = a_src | a_tgt
        b_all = b_src | b_tgt
        # If either has no layer info, assume potential conflict on any layer
        if not a_all or not b_all:
            return True
        return bool(a_all & b_all)

    # Build conflict graphs - both geometric (all crossings) and layer-filtered
    unit_list = list(unit_endpoints.keys())
    geometric_conflicts = {unit_id: set() for unit_id in unit_list}
    conflicts = {unit_id: set() for unit_id in unit_list}

    for i, unit_a in enumerate(unit_list):
        for unit_b in unit_list[i+1:]:
            if units_cross_geometric(unit_a, unit_b):
                # Always add to geometric conflicts
                geometric_conflicts[unit_a].add(unit_b)
                geometric_conflicts[unit_b].add(unit_a)
                # Only add to layer-filtered conflicts if they share a layer (or layer check disabled)
                if not crossing_layer_check or units_share_layer(unit_a, unit_b):
                    conflicts[unit_a].add(unit_b)
                    conflicts[unit_b].add(unit_a)

    # Count total conflicts for reporting
    total_conflicts = sum(len(c) for c in conflicts.values()) // 2
    num_diff_pairs = sum(1 for uid in unit_list if len(unit_to_nets.get(uid, [])) == 2)
    num_single = len(unit_list) - num_diff_pairs
    if num_diff_pairs > 0:
        print(f"MPS: {num_diff_pairs} diff pairs + {num_single} single nets = {len(unit_list)} units with {total_conflicts} crossing conflicts")
    else:
        print(f"MPS: {len(unit_list)} nets with {total_conflicts} crossing conflicts detected")

    # Step 7: Compute route distances for each unit
    unit_distances = _compute_mps_unit_distances(
        pcb_data, unit_list, unit_to_nets, unit_endpoints, bga_exclusion_zones
    )

    # Step 8: Greedy ordering - pick units with fewest conflicts
    ordered_units, round_assignments, round_num = _greedy_order_mps_units(
        unit_list, conflicts, unit_distances, unit_names, reverse_rounds
    )

    # Expand ordered units back to net IDs
    ordered = []
    for unit_id in ordered_units:
        ordered.extend(unit_to_nets.get(unit_id, [unit_id]))

    # Add any nets that weren't in unit_angles (no valid endpoints) at the end
    # These are nets we couldn't determine routing endpoints for
    ordered_set = set(ordered)
    nets_without_endpoints = [nid for nid in net_ids if nid not in ordered_set]
    if nets_without_endpoints:
        print(f"MPS: {len(nets_without_endpoints)} nets without valid endpoints appended at end")
        ordered.extend(nets_without_endpoints)

    if return_extended_info:
        return MPSResult(
            ordered_ids=ordered,
            conflicts=conflicts,
            unit_layers=unit_layers,
            unit_to_nets=unit_to_nets,
            unit_names=unit_names,
            round_assignments=round_assignments,
            num_rounds=round_num,
            geometric_conflicts=geometric_conflicts
        )
    return ordered
