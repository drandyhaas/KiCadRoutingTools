"""
KiCad PCB Writer - Writes routing results to .kicad_pcb files.
"""
from __future__ import annotations

import math
import re
import uuid
from typing import List, Dict, Tuple, Optional

from kicad_parser import Pad, is_kicad_10, _unescape_kicad_string, _track_locked
from routing_utils import pos_key, POSITION_DECIMALS
from geometry_utils import PARTIAL_VIA_TYPES


def _escape_net_name(name: Optional[str]) -> Optional[str]:
    """Escape a net name for a quoted KiCad S-expr token — the exact inverse of
    kicad_parser._unescape_kicad_string (backslash then quote).

    The parser stores each net's DISPLAY name unescaped, but keys name-based net
    dedup on the RAW file text (kicad_parser.extract_nets). So a net whose name
    contains a literal backslash or quote -- e.g. `/GPIO24\\SPI1_RX(MISO)` -- must
    be re-escaped on write, or route.py emits `(net "/GPIO24\\SPI1...")` with a
    SINGLE backslash where the original board had it DOUBLE-escaped. The two raw
    tokens then parse to two different synthetic net_ids for one net, so the
    routed segment lands on a duplicate net and check_drc flags a phantom
    pad-segment/via short against the pad (still on the original id). Compounds
    every route.py step (issue #312, neo6502). Escape backslash FIRST, then quote.
    """
    if name is None:
        return None
    return name.replace('\\', '\\\\').replace('"', '\\"')


_TEXT_LAYER_TOKEN_RE = re.compile(
    r'\(layer\s+(")?([^"\s()]+)(?(1)")(\s+knockout)?\s*\)')


def _text_layer_token(block: str):
    """The item's OWN `(layer ...)` child of a `gr_text`/`gr_text_box`
    block -- the one at depth 1, outside every string -- as a regex match
    (groups: quote, layer name, knockout), else None. String-aware so a text
    whose content spells `(layer "F.Cu")` is not taken for its layer."""
    depth = 0
    in_str = esc = False
    for k, ch in enumerate(block):
        if in_str:
            if esc:
                esc = False
            elif ch == '\\':
                esc = True
            elif ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
        elif ch == '(':
            depth += 1
            if depth == 2:
                m = _TEXT_LAYER_TOKEN_RE.match(block, k)
                if m:
                    return m
        elif ch == ')':
            depth -= 1
    return None


#: A part's text (`fp_text`, or a field drawn on the board) up to its own layer, a copper one. KiCad writes the place and
#: the layer right after the words, so nothing but these stands between.
_WORD = r'(?:"(?:[^"\\]|\\.)*"|[^\s()"]+)'
_FP_COPPER_TEXT_RE = re.compile(
    r'(?P<head>\((?:fp_text\s+\w+|property)\s+' + _WORD + r'(?:\s+' + _WORD + r')?(?:\s*\((?:at|unlocked)\b[^()]*\))*\s*)'
    r'\(layer\s+(?P<q>"?)(?P<layer>(?:F|B|In\d+)\.Cu)(?P=q)(?P<ko>\s+knockout)?\s*\)')
_HIDDEN_RE = re.compile(r'\(hide\s+yes\s*\)|\shide(?=[\s)])')


def _part_text_off_copper(content: str):
    """(CONTENT with each part's own text on copper moved as board text is, how many). A hidden one is not drawn and stays."""
    from kicad_parser import copper_text_destination
    moved = 0

    def on(m):
        nonlocal moved
        tail = content[m.end():_sexpr_block_end(content, m.start())]
        if _HIDDEN_RE.search(re.sub(r'"(?:[^"\\]|\\.)*"', '""', tail)):
            return m.group(0)
        moved += 1
        return f"{m['head']}(layer {m['q']}{copper_text_destination(m['layer'])}{m['q']}{' knockout' if m['ko'] else ''})"
    return _FP_COPPER_TEXT_RE.sub(on, content), moved


def move_copper_text_to_silkscreen(content: str) -> str:
    """
    Move text off copper layers: the board's (`gr_text`, `gr_text_box`) and
    that of its parts (`fp_text`, and a field drawn on the board).

    Text on F.Cu is moved to F.SilkS, text on B.Cu to B.SilkS, and text on
    an inner copper layer to Cmts.User (#2104; the mapping is
    `kicad_parser.copper_text_destination`, which the GUI mover shares).
    Text is not modelled as copper, so text left on copper is a short
    the router never saw; moving it keeps it visible while taking it out of
    copper. A knockout text keeps its `knockout` token on the new layer.

    Args:
        content: Raw PCB file content

    Returns:
        Modified content with text layers changed
    """
    from kicad_parser import copper_text_destination
    count = 0
    inner = 0

    # Find all gr_text blocks by finding "(gr_text" and matching to closing paren
    i = 0
    result_parts = []
    last_end = 0

    while True:
        # Find next gr_text
        start = content.find('(gr_text', i)
        if start == -1:
            break

        # Find the matching closing paren. #1437: string-aware -- a text
        # like "note :(" used to be counted as nesting, the block swallowed
        # the items after it, and their copper (layer ...) went to silk.
        end = _sexpr_block_end(content, start)

        # Extract the gr_text block
        block = content[start:end]

        # The text's own layer token; only a copper layer has a destination.
        layer_match = _text_layer_token(block)
        new_layer = (copper_text_destination(layer_match.group(2))
                     if layer_match else None)
        if new_layer:
            q = layer_match.group(1) or ''
            new_block = (block[:layer_match.start()]
                         + f'(layer {q}{new_layer}{q}'
                         + (' knockout' if layer_match.group(3) else '') + ')'
                         + block[layer_match.end():])

            # Add content before this block, then the modified block
            result_parts.append(content[last_end:start])
            result_parts.append(new_block)
            last_end = end
            if new_layer == 'Cmts.User':
                inner += 1
            else:
                count += 1

        i = end

    # Add remaining content
    result_parts.append(content[last_end:])
    content, of_parts = _part_text_off_copper(''.join(result_parts))

    if count > 0:
        print(f"  Moved {count} text element(s) from copper layers to silkscreen")
    if inner > 0:
        print(f"  Moved {inner} text element(s) from inner copper layers "
              f"to Cmts.User")
    if of_parts > 0:
        print(f"  Moved {of_parts} text element(s) of parts off copper layers")

    return content


# Graphic primitives that make up copper logos/artwork (no net). Functional copper
# is zones / segments / vias / pads — never standalone graphics — so moving these
# off copper is safe and only affects decoration.
#
# ...with ONE exception, #908: a footprint's own `fp_*` copper (a SOT89 tab, a
# PCB antenna, a solder-jumper bridge) IS functional, and the net guard below
# cannot see that, because a footprint shape cannot carry a `(net ...)` in
# KiCad at all. The tags stay listed -- they are still handled -- but the
# DECISION is now owner-aware: see `footprint_copper_is_functional`.
#: The footprint tags the PARSER models as copper (kicad_parser._FP_SHAPE_TAGS).
#: The keep decision below is scoped to exactly these: `fp_curve` is in the tag
#: list above but the parser emits nothing for it, so keeping one on copper
#: would leave it UNMODELLED there -- strictly worse than #146's relocation,
#: and reported to the user as successfully "kept". Keep the two lists in step.
_FP_MODELLED_TAGS = ('fp_poly', 'fp_line', 'fp_arc', 'fp_rect', 'fp_circle')

_GRAPHIC = re.compile(r'\(((?:fp|gr)_(?:poly|line|circle|arc|rect|curve))(?!\w)')
_ON_OUTER_COPPER = re.compile(r'\(layer\s+"([FB])\.Cu"\)')
_FOOTPRINT = re.compile(r'\(footprint\s+"')


def strip_zero_length_edge_cuts(content: str) -> str:
    """Drop null-length Edge.Cuts primitives from board content.

    A segment whose start equals its end draws nothing and mills nothing, but
    KiCad treats it as a MALFORMED OUTLINE: it reports one `invalid_outline`
    violation per occurrence ("segment has null or very small length: 0 nm") and
    then grinds. Measured on the pinci corpus board, which carries 335 of them
    (12 board-level, 323 inside footprints):

        kicad-cli pcb drc, as-is                    656 s
        kicad-cli pcb drc, --refill-zones           543 s
        kicad-cli pcb drc, these primitives removed 2.7 s      (~280x)

    with the real findings unchanged -- the 199 phantom invalid_outline vanish
    and every other violation is byte-identical (shorting_items 8->8,
    solder_mask_bridge 16->16, unconnected 101->101).

    Applied on WRITE, beside move_copper_*_to_silkscreen, because our writers
    copy the input file's text: without this, garbage in the user's source
    passes straight through into the routed board we hand back, and THEIR KiCad
    DRC pays the same cost. The read side already tolerates these (see the
    degenerate-line guard in kicad_parser._extract_board_contours), so this is
    purely about not propagating them.

    Deliberately ONLY the zero-length class. Repairing genuinely OPEN outlines
    (bridging gaps, culling fragments) is a real geometry change that made DRC
    worse on both corpus boards that needed it, and stays opt-in in
    tests/stress/fix_outline_gaps.py.
    """
    removed = 0
    out = []
    i = 0
    # (where the outline's layer is named: a line's block is read within 4000
    # characters of its start, so one with no "Edge.Cuts" there holds none and
    # is left as the walk below would leave it -- unwalked. A board's
    # footprints may carry tens of thousands of lines on other layers)
    from bisect import bisect_left
    edge_at = [e.start() for e in re.finditer(r'"Edge\.Cuts"', content)]
    if not edge_at:
        return content
    for m in re.finditer(r'\((gr_line|fp_line)\b', content):
        if m.start() < i:
            continue
        s0 = m.start()
        k_ = bisect_left(edge_at, s0)
        if k_ == len(edge_at) or edge_at[k_] >= s0 + 4000:
            continue
        depth = 0
        end = None
        for j in range(s0, min(s0 + 4000, len(content))):
            if content[j] == '(':
                depth += 1
            elif content[j] == ')':
                depth -= 1
                if depth == 0:
                    end = j + 1
                    break
        if end is None:
            continue
        blk = content[s0:end]
        if '"Edge.Cuts"' in blk:
            a = re.search(r'\(start ([-\d.]+) ([-\d.]+)\)', blk)
            b = re.search(r'\(end ([-\d.]+) ([-\d.]+)\)', blk)
            if a and b and float(a.group(1)) == float(b.group(1)) \
                    and float(a.group(2)) == float(b.group(2)):
                out.append(content[i:s0])
                i = end
                removed += 1
    if not removed:
        return content
    out.append(content[i:])
    print(f"Dropped {removed} zero-length Edge.Cuts primitive(s) "
          f"(KiCad grades these as invalid_outline and slows to a crawl)")
    return ''.join(out)


def _on_a_part(content: str, at: int, told: Dict[int, bool]) -> bool:
    """Is the shape that begins at `at` drawn by a part, i.e. by a footprint
    with pads, whose copper this tool must not relocate (#908)? Asked of the
    text it stands in rather than of a reference, which cannot say WHICH block
    on a board that spells one reference twice. `told`: the answers so far, by
    where the footprint begins."""
    from kicad_parser import (find_matching_paren, footprint_pad_count,
                              footprint_copper_is_functional)
    start = content.rfind('(footprint', 0, at)
    while start >= 0 and not _FOOTPRINT.match(content, start):
        start = content.rfind('(footprint', 0, start)
    if start >= 0 and start not in told:
        end = find_matching_paren(content, start)
        told[start] = at < end and footprint_copper_is_functional(
            footprint_pad_count(content[start:end]))
    return start >= 0 and told[start]


_BARE_PAREN = re.compile(r'[()]')


def _bare_paren_end(content: str, start: int) -> int:
    """Index past the `)` closing the `(` at `start`, counting EVERY paren
    (quoted ones too), or `start` when it never closes.

    Exactly the per-character depth walk `move_copper_graphics_to_silkscreen`
    always used, jumping between parens with a C-level regex scan instead of
    stepping each character in Python. Deliberately NOT `find_matching_paren`:
    that one skips quoted parens, and changing which block a shape spans is a
    behaviour change, not a speedup.
    """
    depth = 0
    for m in _BARE_PAREN.finditer(content, start):
        if m.group() == '(':
            depth += 1
        else:
            depth -= 1
            if depth == 0:
                return m.end()
    return start


def move_copper_graphics_to_silkscreen(content: str) -> str:
    """Move graphic primitives (logos / artwork drawn as polys, lines, arcs, ...)
    from copper layers to silkscreen, mirroring move_copper_text_to_silkscreen:
    F.Cu -> F.SilkS, B.Cu -> B.SilkS.

    Only NET-LESS copper graphics (e.g. a copper OSHW logo, net 0 / no net) are
    moved: unmodelled by the router, plane pours and routed copper run straight
    over them and short (orangecrab: one F.Cu logo shorted ~30 plane traces/vias);
    relocating to silkscreen preserves them visually while taking them out of
    copper. A NET-TIED copper graphic is real functional copper (#337 models it
    as an immutable obstacle and DRC treats it as copper) and is LEFT IN PLACE --
    moving it would delete a real connection.

    #908: that net guard is a NO-OP for footprint shapes, because a footprint
    shape cannot carry a `(net ...)` in KiCad -- so until now EVERY `fp_*`
    copper shape was relocated, and the corpus says what that costs: esp_prog
    1, watchy 12, tigard 1, ulx3s 6, orangecrab_ext_pll 4 shapes moved off
    copper on every single write. watchy's is a PCB antenna; esp_prog's is the
    SOT89 tab under U2. Deleting a component's own land-pattern copper from a
    board this tool was asked to route is not a routing decision to make.

    The owner decides instead (`footprint_copper_is_functional`): a footprint
    WITH pads owns functional copper, which stays and is now modelled by the
    parser; a footprint with NO pads is a logo, which keeps #146's treatment
    exactly. Board-level `gr_*` is untouched by this change.
    """
    kept = 0
    count = 0
    told: Dict[int, bool] = {}
    result_parts = []
    last_end = 0
    # (from one mention of an outer copper layer to the next, and only the last
    # shape begun between them can be the one it is said of: a board's
    # footprints may hold a hundred thousand shapes on other layers)
    seen = 0
    for on in _ON_OUTER_COPPER.finditer(content):
        if on.start() < seen:
            continue
        start = max(content.rfind('(fp_', seen, on.start()),
                    content.rfind('(gr_', seen, on.start()))
        seen = on.end()
        shape = _GRAPHIC.match(content, start) if start >= 0 else None
        end = _bare_paren_end(content, start) if shape else -1
        if end < on.end():
            continue
        seen = end
        block = content[start:end]
        # #337: a NET-TIED copper graphic is FUNCTIONAL copper (the router
        # models it as an immutable obstacle and check_drc treats it as
        # copper) -- relocating it to silk would DELETE a real connection and
        # re-expose the shorts #337 catches. Only net-less decoration (a
        # copper logo, net 0 / no net) is safe to move off copper.
        net_match = re.search(r'\(net\s+(\d+)(?:\s+"([^"]*)")?\)', block)
        if net_match and (int(net_match.group(1)) != 0
                          or (net_match.group(2) or '') != ''):
            continue
        # #369 A6: KiCad 10 boards reference nets by NAME only -- the
        # numeric-first regex missed (net "GND") entirely, classing real
        # net-tied copper as decoration and deleting the connection the
        # router still models (#337 immutable-copper class).
        name_match = re.search(r'\(net\s+"((?:[^"\\]|\\.)*)"\)', block)
        if name_match and name_match.group(1) != '':
            continue
        if shape.group(1) in _FP_MODELLED_TAGS and _on_a_part(content, start, told):
            # #908: this footprint has pads, so its copper is the part's
            # own land pattern, not decoration. Leave it on copper -- the
            # parser models it, so nothing routes over it any more.
            kept += 1
            continue
        layer = f'(layer "{on.group(1)}.Cu")'
        result_parts += content[last_end:start], block.replace(layer, layer.replace('.Cu', '.SilkS'))
        last_end = end
        count += 1
    if count:
        content = ''.join((*result_parts, content[last_end:]))

    if count > 0:
        print(f"  Moved {count} copper graphic(s)/logo(s) to silkscreen")
    if kept > 0:
        # Disclose what was KEPT, not only what was moved: this copper used to
        # disappear from the deliverable silently (#908).
        print(f"  Kept {kept} footprint copper shape(s) on copper "
              f"(a part's own land pattern, not decoration)")

    return content


#: Coordinates are written on KiCad's 1 nm grid (``:.6f`` mm). Rounding moves a
#: written line by at most half a nanometre along each axis, so two facing
#: edges laid exactly at a rule can read up to sqrt(2) nm inside it in the file
#: -- a diagonal diff pair coupled at its clearance does. KiCad grades
#: clearance with a 0.5 um epsilon and never sees it; a margin-0 check_drc
#: grade does.
EDGE_ROUNDING_MM = 2 ** 0.5 * 1e-6


_TRACK_UUID_RE = re.compile(r'\((?:uuid|tstamp)\s+"?([^")\s]+)"?\s*\)')
_TRACK_WIDTH_RE = re.compile(r'\(width\s+[-\d.eE+]+\s*\)')


def _no_layer(what: str, layers, x: float, y: float, net) -> bool:
    """Whether one of `layers` names a SET of layers ('*.Cu', 'F&B.Cu'), as a
    pad's list may. KiCad refuses a whole board for one track or via on such a
    name, so the item is left out of the file, and said: what it was to join is
    open in the file's own check, not lost with the board."""
    bad = next((l for l in layers if '*' in l or '&' in l), None)
    if bad is not None:
        print(f"ERROR: a {what} of net {net} at ({x:.3f}, {y:.3f}) is on '{bad}', which is no layer: "
              f"left out, for KiCad would not open the board. Please report this.")
    return bad is not None


def generate_segment_sexpr(start: Tuple[float, float], end: Tuple[float, float],
                           width: float, layer: str, net_id: int,
                           net_name: str = None, mask_exposed: bool = False,
                           mask_margin: float = None) -> str:
    """Generate KiCad S-expression for a track segment. '' for one on a name that is no layer (`_no_layer`).

    Args:
        net_name: If provided, output KiCad 10 format (net "name") instead of (net id).
        mask_exposed, mask_margin: a track with exposed copper (Segment's fields of these names).
    """
    if _no_layer('track', (layer,), *start, net_name if net_name is not None else net_id):
        return ''
    layer_str = f'(layer "{layer}")'
    if mask_exposed:
        layer_str = f'(layers "{layer}" "{layer.split(".")[0]}.Mask")' + (
            f'\n\t\t(solder_mask_margin {mask_margin})' if mask_margin is not None else '')
    net_str = f'(net "{_escape_net_name(net_name)}")' if net_name is not None else f'(net {net_id})'
    return f'''	(segment
		(start {start[0]:.6f} {start[1]:.6f})
		(end {end[0]:.6f} {end[1]:.6f})
		(width {width})
		{layer_str}
		{net_str}
		(uuid "{uuid.uuid4()}")
	)'''


def generate_gr_line_sexpr(start: Tuple[float, float], end: Tuple[float, float],
                           width: float, layer: str) -> str:
    """Generate KiCad S-expression for a graphic line (for non-copper layers)."""
    return f'''	(gr_line
		(start {start[0]:.6f} {start[1]:.6f})
		(end {end[0]:.6f} {end[1]:.6f})
		(stroke
			(width {width})
			(type solid)
		)
		(layer "{layer}")
		(uuid "{uuid.uuid4()}")
	)'''


DEFAULT_VIA_TENTING = {'tenting': '(front yes) (back yes)'}

#: The first board file format whose booleans are `yes`/`no` (KiCad 8's "V8
#: file format normalization"). KiCad 6/7 write a free via as a bare `(free)`
#: and their parser refuses `(free yes)` (it expects `)` right after the
#: token); KiCad 8 and later read both spellings.
FREE_VIA_BOOL_MIN_VERSION = 20231014


def via_free_sexpr(free: bool, file_version: int = None) -> str:
    """The `(free ...)` token of a via block, or '' for a via that is not free.

    A FREE via keeps the net the file gives it: KiCad's connectivity pass
    never re-nets it from the copper it touches. A via with no track or pad of
    its own net -- a stitching via whose only connection is its pour -- needs
    it, because otherwise `pcbnew.LoadBoard` and kicad-cli give it the net of
    whatever stored zone fill it sits in (#2067). KiCad's own via tool sets it
    on exactly that via: one placed on a zone, with no track or pad under it.

    `file_version` is the `(version N)` of the board the via is written into;
    before `FREE_VIA_BOOL_MIN_VERSION` the token is the bare `(free)` that
    format's reader takes. None writes `(free yes)`."""
    if not free:
        return ""
    if file_version and file_version < FREE_VIA_BOOL_MIN_VERSION:
        return "\n\t\t(free)"
    return "\n\t\t(free yes)"

VIA_PROTECTION_TOKEN_ORDER = ('tenting', 'covering', 'plugging', 'capping', 'filling')




def via_protection_sexpr(tenting_attrs: dict = None,
                         net_name: str = None,
                         inherit_when_unspecified: bool = False) -> str:
    """The `(tenting ...)` / `(covering ...)` / ... fragment to emit for a via.

    `tenting_attrs` is a Via's parsed spec ({token: raw inner text}); passing it
    keeps what the board actually specified. Without one, NOTHING is emitted,
    in either dialect, so the via inherits the board's `(setup ...)` (see the
    comment below for why the old front+back default was retired). The one
    spec the tool itself decides is #962's Type VII on a via it added in a pad
    or paste opening, and that arrives here as an ordinary `tenting_attrs`
    (`fab_notes.via_protection_stamps`).

      a real spec, either way   -> emit it
      no spec                   -> emit NOTHING (the via inherits the board)

    `inherit_when_unspecified` no longer changes the output (#741 made
    inheriting the behaviour in all cases). Callers still pass True whenever
    they RE-PLACE a via -- rip-up, sub-grid nudge, tap relocation -- because it
    records at the call site that the via ALREADY EXISTED.

    A KEYWORD rather than a sentinel value, deliberately. A sentinel object has
    to survive being copied, and the copy idiom this repo actually uses for a
    spec is `dict(via.tenting_attrs or {})` (fanout_clearance.py, repair_planes.py)
    -- which turns any dict-shaped sentinel back into a plain `{}` and silently
    restores the bug. Carrying the DECISION separately from the VALUE cannot be
    undone by copying the value.
    """
    # No spec -> emit NOTHING, in either dialect. The via then carries no
    # protection token, which in KiCad means `*_MODE_FROM_BOARD`: it follows the
    # board's own `(setup ...)` policy.
    #
    # This used to fall through to DEFAULT_VIA_TENTING on KiCad-10 output, and
    # that was wrong in KiCad's own terms. Probed against pcbnew 10.0.0: a via
    # left at FROM_BOARD serialises with NO token, and the token appears ONLY
    # when the via explicitly overrides -- so stamping one converted an
    # inheriting via into an OVERRIDE, which is not a thing this tool was ever
    # asked to decide.
    #
    # Measured cost of the old behaviour, over 886 corpus boards: three
    # (nanovoltmeter_marge, hexberry_fpga, pedal_404) declare
    # `(tenting (front no) (back no))` board-wide -- do not tent -- and every
    # via the tool added to them was stamped `(front yes) (back yes)`, silently
    # contradicting the board. Tenting a via meant to stay exposed is a fab
    # error, not a cosmetic one. On a board whose policy is KiCad's factory
    # default the two agree, which is why this hid for so long.
    #
    # `inherit_when_unspecified` is therefore now the behaviour in ALL cases.
    # The parameter is kept because callers pass it and it still records, at the
    # call site, that a via ALREADY EXISTED -- see generate_via_sexpr.
    spec = tenting_attrs if tenting_attrs else {}
    if not spec:
        return ""
    def _one(token: str, inner: str) -> str:
        # The parsed inner text keeps the source file's line breaks and tabs;
        # collapse them so the re-emitted token reads on one line. Same s-expr.
        inner = " ".join((inner or '').split())
        return f"({token} {inner})" if inner else f"({token})"

    parts = [_one(t, spec[t]) for t in VIA_PROTECTION_TOKEN_ORDER if t in spec]
    # Emit an unrecognised token rather than dropping it -- losing the spec is
    # the bug being fixed.
    parts += [_one(t, v) for t, v in spec.items()
              if t not in VIA_PROTECTION_TOKEN_ORDER]
    return "".join(f"\n\t\t{p}" for p in parts)


def stamp_via_protection_in_content(content: str, stamps_by_uuid: dict):
    """Insert a protection spec into the `(via ...)` blocks named by uuid (#962).

    `stamps_by_uuid` is {via uuid: {token: inner}}. The tokens are inserted
    where `generate_via_sexpr` writes them, just before the block's `(net ...)`.
    Only tokens the block does NOT already carry are inserted: a token in the
    file is the designer's or an earlier stamp and is never rewritten, so a
    tenting-only via gains just the capping/filling it lacked (the stamp rule,
    `fab_notes.via_protection_stamps`, has already declined any via that decides
    capping or filling itself). Blocks come from the parser's own
    paren-balanced `_via_blocks` scan, so a stamp cannot land in the wrong via
    (#748). Returns `(content, n_stamped)`.
    """
    if not stamps_by_uuid:
        return content, 0
    from kicad_parser import _via_blocks
    uuid_re = re.compile(r'\(uuid\s+"([^"]+)"\)')
    edits = []
    for start, blk in _via_blocks(content):
        um = uuid_re.search(blk)
        if not um or um.group(1) not in stamps_by_uuid:
            continue
        # only the tokens the block does not carry yet; one in the file is the
        # designer's or an earlier stamp and is never rewritten
        missing = {t: v for t, v in stamps_by_uuid[um.group(1)].items()
                   if not re.search(r'\(' + re.escape(t) + r'[\s)]', blk)}
        if not missing:
            continue
        k = blk.find('(net')
        if k < 0:
            k = blk.find('(uuid')
        if k < 0:
            continue
        # insert the tokens, then re-open the line for `(net ...)`
        edits.append((start + k, via_protection_sexpr(missing).lstrip() + '\n\t\t'))
    if not edits:
        return content, 0
    out, pos = [], 0
    for at, text in sorted(edits):
        out.append(content[pos:at])
        out.append(text)
        pos = at
    out.append(content[pos:])
    return ''.join(out), len(edits)


def strip_via_protection_in_content(content: str, drops_by_uuid: dict):
    """Remove protection tokens from the `(via ...)` blocks named by uuid (#1367).

    `drops_by_uuid` is {via uuid: [token, ...]}. Only a token that is a direct
    child of the via block is removed, together with the line it stands on.
    The inverse of `stamp_via_protection_in_content`: it undoes the explicit
    tokens a pcbnew re-save wrote onto vias that had none, so the via inherits
    the board's `(setup ...)` again. Returns `(content, n_vias_edited)`."""
    if not drops_by_uuid:
        return content, 0
    from kicad_parser import _via_blocks
    uuid_re = re.compile(r'\(uuid\s+"([^"]+)"\)')
    edits = []   # (absolute start, absolute end) spans to delete
    n_vias = 0
    for start, blk in _via_blocks(content):
        um = uuid_re.search(blk)
        if not um or um.group(1) not in drops_by_uuid:
            continue
        spans = []
        depth, in_str, i = 0, False, 0
        while i < len(blk):
            c = blk[i]
            if in_str:
                if c == '\\':
                    i += 2
                    continue
                if c == '"':
                    in_str = False
            elif c == '"':
                in_str = True
            elif c == '(':
                depth += 1
                if depth == 2:
                    m = re.match(r'\(([A-Za-z_]+)', blk[i:])
                    if m and m.group(1) in drops_by_uuid[um.group(1)]:
                        j, d2, s2 = i, 0, False
                        while j < len(blk):
                            cj = blk[j]
                            if s2:
                                if cj == '\\':
                                    j += 2
                                    continue
                                if cj == '"':
                                    s2 = False
                            elif cj == '"':
                                s2 = True
                            elif cj == '(':
                                d2 += 1
                            elif cj == ')':
                                d2 -= 1
                                if d2 == 0:
                                    break
                            j += 1
                        k = i
                        while k > 0 and blk[k - 1] in ' \t':
                            k -= 1
                        if k > 0 and blk[k - 1] == '\n':
                            k -= 1
                        spans.append((start + k, start + j + 1))
            elif c == ')':
                depth -= 1
            i += 1
        if spans:
            edits.extend(spans)
            n_vias += 1
    if not edits:
        return content, 0
    out, pos = [], 0
    for a, b in sorted(edits):
        out.append(content[pos:a])
        pos = b
    out.append(content[pos:])
    return ''.join(out), n_vias


def via_net_name(net_id: int, net_id_to_name: dict) -> Optional[str]:
    """This board's name for a net id, or None to mean "use the numeric dialect".

    THE one resolver for every via emit site (#749 D). `net_id_to_name` has no
    key `0` on a NAME-net board -- `extract_nets` records `name_to_id[""] = 0`
    there but never builds a Net for id 0 (a numeric board's table declares
    `(net 0 "")`, so its map carries `{0: ''}`) -- so a legitimate no-net via
    missed the lookup at every site and fell back to numeric. Measured:
    orangecrab_ext_pll resolves 169 nets and has no key 0.

    That mattered more than a cosmetic dialect slip. `generate_via_sexpr` picks
    the net dialect from `net_name` and the protection tokens from
    `tenting_attrs` INDEPENDENTLY, so a numeric `(net N)` emitted alongside a
    spec used to be a shape `extract_vias` could not read back at all -- the
    barrel vanished from the model rather than merely losing its spec (#748,
    fixed in the parser; this keeps the writer from producing the shape in the
    first place). It also keeps a name-net board from acquiring numeric refs,
    the mixed-dialect state `tests/stress/fix_mixed_net_refs.py` exists to undo.

    An id the map genuinely does not know still answers None: that is a caller
    passing an id from another board, and guessing a name for it would be worse
    than the numeric ref.
    """
    if not net_id_to_name:
        return None
    name = net_id_to_name.get(net_id)
    return '' if name is None and net_id == 0 else name


def generate_via_sexpr(x: float, y: float, size: float, drill: float,
                       layers: List[str], net_id: int, free: bool = False,
                       net_name: str = None, tenting_attrs: dict = None,
                       inherit_when_unspecified: bool = False,
                       via_type: str = None, file_version: int = None) -> str:
    """Generate KiCad S-expression for a via. '' for one on a name that is no
    layer (`_no_layer`).

    Args:
        free: If True, marks the via free so KiCad keeps its net instead of
            re-assigning it from the copper it touches (see via_free_sexpr).
        file_version: The `(version N)` of the board this via is written
            into. Pass it with `free`: a KiCad 6/7 file takes `(free)`, not
            `(free yes)`.
        net_name: If provided, output KiCad 10 format (net "name") instead of (net id).
        tenting_attrs: The via's own protection spec as parsed from the board
            (Via.tenting_attrs). Pass it for any via that already existed so a
            ripped-and-re-placed via keeps its real tenting/plugging/filling
            (#489 §8). None or {} emits no token: the via inherits the
            board's `(setup ...)`.
        inherit_when_unspecified: Pass True alongside it for a RE-PLACED via.
            An empty spec then emits nothing, so a via that was inheriting the
            board's `(setup (tenting ...))` keeps inheriting it rather than
            gaining an explicit token it never had (#741). See
            via_protection_sexpr.
        via_type: The via's own Via.via_type. 'blind' / 'buried' / 'micro'
            writes KiCad's type word; anything else writes none, which KiCad
            loads as a THROUGH via whatever `layers` says. Pass it for any via
            that already existed: without the word a re-emitted microvia ships
            as a through via (found reviewing #1268). A via the tool adds is a
            through via and passes None. The word is written verbatim, so a
            `buried` (KiCad 10's word, which KiCad 9 refuses to load) only ever
            goes back into the KiCad 10 file it was read from.
    """
    if _no_layer('via', layers, x, y, net_name if net_name is not None else net_id):
        return ''
    layers_str = '" "'.join(layers)
    type_word = f' {via_type}' if via_type in PARTIAL_VIA_TYPES else ''
    free_str = via_free_sexpr(free, file_version)
    net_str = f'(net "{_escape_net_name(net_name)}")' if net_name is not None else f'(net {net_id})'
    # KiCad 10 adds structured tenting/covering/plugging fields after layers
    tenting_str = via_protection_sexpr(tenting_attrs, net_name,
                                      inherit_when_unspecified)
    return f'''	(via{type_word}
		(at {x:.6f} {y:.6f})
		(size {size})
		(drill {drill})
		(layers "{layers_str}"){tenting_str}{free_str}
		{net_str}
		(uuid "{uuid.uuid4()}")
	)'''


def generate_gr_text_sexpr(text: str, x: float, y: float, layer: str,
                           size: float = 0.5, angle: float = 0) -> str:
    """Generate KiCad S-expression for a graphic text label."""
    return f'''	(gr_text "{text}"
		(at {x:.6f} {y:.6f} {angle})
		(layer "{layer}")
		(uuid "{uuid.uuid4()}")
		(effects
			(font
				(size {size} {size})
				(thickness 0.1)
			)
		)
	)'''


def _polygon_area(poly) -> float:
    """Unsigned shoelace area of a polygon given as [(x, y), ...]."""
    a = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i][0], poly[i][1]
        x2, y2 = poly[(i + 1) % n][0], poly[(i + 1) % n][1]
        a += x1 * y2 - x2 * y1
    return abs(a) / 2.0


def _point_in_polygon(x: float, y: float, poly) -> bool:
    """Even-odd ray cast. Boundary cases are don't-care here: this only feeds
    the overlap test, and a zone grazing another's edge needs no tie-break."""
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i][0], poly[i][1]
        x2, y2 = poly[(i + 1) % n][0], poly[(i + 1) % n][1]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def _segments_properly_cross(p1, p2, p3, p4) -> bool:
    """True only when p1p2 and p3p4 cross TRANSVERSALLY. Collinear or merely
    touching segments are excluded on purpose -- see _polygons_overlap."""
    def orient(a, b, c):
        v = ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
        # int(), not bare bool arithmetic: zone points reach here as numpy
        # scalars on some boards, and numpy 2.x REMOVED np.bool_ - np.bool_
        # (TypeError). That killed route_planes outright -- the step wrote no
        # board, downstream steps hit FileNotFoundError, and the board was
        # dropped from grading as chain=BROKEN rather than reported. Identical
        # for Python floats (bool is an int subclass).
        return int(v > 1e-12) - int(v < -1e-12)
    d1, d2 = orient(p3, p4, p1), orient(p3, p4, p2)
    d3, d4 = orient(p1, p2, p3), orient(p1, p2, p4)
    return d1 * d2 < 0 and d3 * d4 < 0


def _overlap_area(pa, pb, samples: int = 64) -> float:
    """Approximate shared area (mm^2) of two outlines, by sampling a fixed grid
    over their bounding-box intersection.

    Deliberately NOT exact polygon clipping: all we need is "is the contested
    region big enough to hold copper", and an exact clipper (shapely) is only
    LAZILY importable here -- KiCad's bundled Python may not have it, and a
    silent fallback would let the GUI and CLI assign DIFFERENT priorities,
    which is the CLI/GUI drift this codebase keeps getting bitten by. A fixed
    grid is pure Python, dependency-free and deterministic, so both front ends
    always agree.
    """
    ax1 = min(p[0] for p in pa); ax2 = max(p[0] for p in pa)
    ay1 = min(p[1] for p in pa); ay2 = max(p[1] for p in pa)
    bx1 = min(p[0] for p in pb); bx2 = max(p[0] for p in pb)
    by1 = min(p[1] for p in pb); by2 = max(p[1] for p in pb)
    x1, x2 = max(ax1, bx1), min(ax2, bx2)
    y1, y2 = max(ay1, by1), min(ay2, by2)
    if x2 <= x1 or y2 <= y1:
        return 0.0
    box = (x2 - x1) * (y2 - y1)
    hits = 0
    for i in range(samples):
        x = x1 + (i + 0.5) * (x2 - x1) / samples
        for j in range(samples):
            y = y1 + (j + 0.5) * (y2 - y1) / samples
            if _point_in_polygon(x, y, pa) and _point_in_polygon(x, y, pb):
                hits += 1
    return box * hits / float(samples * samples)


def _polygons_overlap(pa, pb, eps: float = 0.02,
                      min_area: float = 0.01) -> bool:
    """True when two zone outlines contend for a MEANINGFUL patch of copper.

    Two things must not count as overlap, and each bit us in turn:

    * ADJACENCY. route_planes' split regions tile the layer, so neighbours
      share a boundary and their vertices lie exactly ON each other's edges --
      where the even-odd rule is undefined, so a plain point-in-polygon test
      calls adjacent pairs "overlapping".
    * NUMERICAL SLIVERS. Those shared boundaries are floating point, so
      neighbouring edges routinely cross by nanometres. Topology alone
      (transversal crossing / vertex containment) flags those too: on
      scalenode_cm4 it reported 31 contending pairs of which exactly ONE had
      real area -- 29 were under 1e-4 mm^2. Re-prioritising those would have
      changed the fill of zone pairs that were never ambiguous.

    So: cheap topology first (bbox reject, transversal crossing, or a vertex
    nudged INWARD toward its own centroid -- which catches nesting, where no
    edges cross), then an AREA test. `min_area` = 0.01 mm^2 is a 0.1x0.1mm
    patch, min_thickness scale: a thinner contested region is opened away by
    the fill's own minimum-thickness rule, so who "wins" it cannot matter.
    Measured corpus areas separate cleanly either side of it (noise <= 1e-4,
    real >= 0.01), so the threshold is not near anything.
    """
    if not pa or not pb:
        return False
    ax1 = min(p[0] for p in pa); ax2 = max(p[0] for p in pa)
    ay1 = min(p[1] for p in pa); ay2 = max(p[1] for p in pa)
    bx1 = min(p[0] for p in pb); bx2 = max(p[0] for p in pb)
    by1 = min(p[1] for p in pb); by2 = max(p[1] for p in pb)
    if ax2 < bx1 or bx2 < ax1 or ay2 < by1 or by2 < ay1:
        return False

    na, nb = len(pa), len(pb)
    topo = False
    for i in range(na):
        if topo:
            break
        a1, a2 = pa[i], pa[(i + 1) % na]
        for j in range(nb):
            if _segments_properly_cross(a1, a2, pb[j], pb[(j + 1) % nb]):
                topo = True
                break

    if not topo:
        def nudged_inside(poly, other):
            cx = sum(p[0] for p in poly) / len(poly)
            cy = sum(p[1] for p in poly) / len(poly)
            for p in poly:
                x, y = p[0], p[1]
                dx, dy = cx - x, cy - y
                n = (dx * dx + dy * dy) ** 0.5
                if n < 1e-12:
                    continue
                if _point_in_polygon(x + dx / n * eps, y + dy / n * eps, other):
                    return True
            return False
        topo = nudged_inside(pa, pb) or nudged_inside(pb, pa)

    return topo and _overlap_area(pa, pb) >= min_area


def zone_overlap_priorities(zones) -> List[int]:
    """Priorities that make an overlapping set of zones fill DETERMINISTICALLY.

    `zones` is a list of (layer, net_id, polygon_points); the return value is a
    parallel list of priorities.

    KiCad fills higher-priority zones first and only lower-priority zones pull
    back, so overlapping zones left at the SAME priority have no defined winner
    and KiCad falls back to KIID (UUID) order. We mint a fresh uuid4 for every
    zone we write, so that made the fill -- and therefore island topology and
    connectivity -- vary between runs over identical copper (usp_obc_v7: a
    nested Net-(U5-GND) pour inside the GND pour, both priority 0 on In1.Cu,
    graded "1 net unconnected" on 4 of 6 UUID rolls). Emitting distinct
    priorities removes the ambiguity at the source.

    SMALLER area wins (higher priority). A pour nested inside a bigger one is
    there precisely because it must own that patch -- give the big pour the tie
    and the small one gets carved up, which is the failure we started from.
    Ties break on (net_id, index) so the result never depends on dict order.
    Zones that overlap nothing keep priority 0, so boards that never had the
    ambiguity are byte-for-byte unaffected.

    Zones of ONE net that overlap at equal priority are split too, and only
    them. Their copper merges either way, but KiCad's DRC reports two
    overlapping zones at equal priority as `zones_intersect`, an ERROR, same
    net or not: argus_mainboard's split In2.Cu plane wrote a GND region piece
    and the whole-layer GND background both at priority 0. The smaller gets a
    level just above the larger and the layer is renumbered in (priority,
    level) order, so every other pair of zones keeps its order AND its ties. It
    has to: ranking the piece by area with the rest put it above the +3V3
    zones it only borders, and they pulled back from it (11 mm2 of In2.Cu
    changed hands on argus).
    """
    n = len(zones)
    prio = [0] * n
    # Group by layer: zones on different layers never contend.
    by_layer: Dict[str, List[int]] = {}
    for i, (layer, _nid, _poly) in enumerate(zones):
        by_layer.setdefault(layer, []).append(i)

    for _layer, idxs in by_layer.items():
        # Connected components of the "overlaps" relation: only zones that
        # actually contend need separated priorities.
        parent = {i: i for i in idxs}

        def find(a):
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        for pos, i in enumerate(idxs):
            for j in idxs[pos + 1:]:
                if zones[i][1] == zones[j][1]:
                    continue  # same net: split below, without reordering anything
                if _polygons_overlap(zones[i][2], zones[j][2]):
                    ri, rj = find(i), find(j)
                    if ri != rj:
                        parent[ri] = rj

        groups: Dict[int, List[int]] = {}
        for i in idxs:
            groups.setdefault(find(i), []).append(i)

        for members in groups.values():
            if len(members) < 2:
                continue  # no contention -> leave at 0
            ordered = sorted(members,
                             key=lambda i: (-_polygon_area(zones[i][2]),
                                            zones[i][1], i))
            for rank, i in enumerate(ordered):
                prio[i] = rank

        # same-net zones overlapping at EQUAL priority: a level each, the
        # smaller higher, then the layer renumbered densely by (priority,
        # level) -- identical numbers when no such tie exists
        same = {i: i for i in idxs}

        def top(a):
            while same[a] != a:
                same[a] = same[same[a]]
                a = same[a]
            return a

        for pos, i in enumerate(idxs):
            for j in idxs[pos + 1:]:
                if (zones[i][1] == zones[j][1] and prio[i] == prio[j]
                        and _polygons_overlap(zones[i][2], zones[j][2])):
                    ri, rj = top(i), top(j)
                    if ri != rj:
                        same[ri] = rj
        level = {i: 0 for i in idxs}
        ties: Dict[int, List[int]] = {}
        for i in idxs:
            ties.setdefault(top(i), []).append(i)
        for members in ties.values():
            if len(members) > 1:
                for lv, i in enumerate(sorted(members, key=lambda i: (-_polygon_area(zones[i][2]), i))):
                    level[i] = lv
        dense = {k: r for r, k in enumerate(sorted({(prio[i], level[i]) for i in idxs}))}
        for i in idxs:
            prio[i] = dense[(prio[i], level[i])]
    return prio


#: The thermal-relief spoke geometry every pour route_planes writes (the
#: Planes tab sets the same two numbers on its pcbnew ZONE), named so that
#: replacing a designer's pour can say what its spokes become (#1329).
ZONE_THERMAL_GAP = 0.2
ZONE_THERMAL_BRIDGE_WIDTH = 0.2


def clearance_the_fill_holds(clearance: float) -> float:
    """CLEARANCE, or the next larger (by 0.1 um) at which KiCad's fill keeps
    one pour as far from another as its own check asks.

    The fill cuts a pour back from one of a higher priority by that one's
    outline grown by the clearance, by 5 um that a polygon may stand off an
    arc and by 0.5 um. A corner is drawn with as many sides as those 5 um ask
    for, ROUNDED to a whole number, 8 at least: rounded down from just under a
    half, the middle of a side comes up to 5.6 um in. The check compares two
    pours to the nanometre and then names KiCad's own fill: 0.107 mm asked,
    0.106994 there (10.0.6 and 10.0.9)."""
    error, more = 0.005, 0.0055
    while clearance > 0:
        r = clearance + more
        sides = max(8, round(math.pi / math.acos(1.0 - error / r)))
        if r * (1.0 - math.cos(math.pi / sides)) <= more:
            break
        clearance = round(clearance + 1e-4, 4)
    return clearance


def generate_zone_sexpr(
    net_id: int,
    net_name: str,
    layer: str,
    polygon_points: List[Tuple[float, float]],
    clearance: float = 0.2,
    min_thickness: float = 0.1,
    thermal_gap: float = ZONE_THERMAL_GAP,
    thermal_bridge_width: float = ZONE_THERMAL_BRIDGE_WIDTH,
    direct_connect: bool = True,
    use_net_name: bool = False,
    priority: int = 0,
    holes: List[List[Tuple[float, float]]] = (),
    name: str = ''
) -> str:
    """Generate KiCad S-expression for a filled copper zone.

    Args:
        net_id: Net ID (e.g., 690 for GND)
        net_name: Net name string (e.g., "GND")
        layer: Copper layer (e.g., "B.Cu", "In1.Cu")
        polygon_points: List of (x, y) coordinates defining zone boundary
        clearance: Clearance from other copper in mm
        min_thickness: Minimum copper thickness in mm
        thermal_gap: Gap for thermal relief spokes
        thermal_bridge_width: Width of thermal bridges
        direct_connect: If True, use solid/direct pad connections; if False, use thermal relief
        use_net_name: If True, output KiCad 10 format (net "name") instead of (net id)
        priority: Fill priority. KiCad fills HIGHER priority zones first and only
            LOWER-priority zones pull back, so two OVERLAPPING zones left at the
            same priority have no defined winner -- KiCad tie-breaks on the zones'
            KIIDs, i.e. on their UUIDs. Since we mint a fresh uuid4 per run, that
            made the FILL itself vary run to run over bit-identical copper:
            usp_obc_v7 (a Net-(U5-GND) pour nested wholly inside the GND pour,
            both priority 0 on In1.Cu) graded "1 net unconnected" on 4 of 6 UUID
            rolls. Overlapping zones must therefore be emitted at DISTINCT
            priorities -- see zone_overlap_priorities().
        holes: The zone's cut-outs, outlines the fill never enters (Zone.holes)
        name: What the designer reads in KiCad's list of zones (Zone.name)

    Returns:
        S-expression string for the zone
    """
    clearance = clearance_the_fill_holds(clearance)
    # Format polygon points
    pts_lines = []
    for x, y in polygon_points:
        pts_lines.append(f"(xy {x:.6f} {y:.6f})")
    pts_str = " ".join(pts_lines)

    # Connect pads mode: "yes" for direct solid connection, omit for thermal relief
    if direct_connect:
        connect_pads_str = f'''(connect_pads yes
		(clearance {clearance})
	)'''
    else:
        connect_pads_str = f'''(connect_pads
		(clearance {clearance})
	)'''

    # KiCad 10: (net "name"), no (net_name ...) line; KiCad 9: (net id) + (net_name "name")
    if use_net_name:
        net_lines = f'(net "{_escape_net_name(net_name)}")'
    else:
        net_lines = f'(net {net_id})\n\t\t(net_name "{_escape_net_name(net_name)}")'

    # KiCad 10 removes (filled_areas_thickness no) and adds (island_removal_mode 0) in fill
    if use_net_name:
        fill_block = f'''(fill yes
			(thermal_gap {thermal_gap})
			(thermal_bridge_width {thermal_bridge_width})
			(island_removal_mode 0)
		)'''
        extra_zone_props = ''
    else:
        fill_block = f'''(fill yes
			(thermal_gap {thermal_gap})
			(thermal_bridge_width {thermal_bridge_width})
		)'''
        extra_zone_props = '\n\t\t(filled_areas_thickness no)'

    priority_str = f'\n\t\t(priority {int(priority)})' if priority else ''
    name_str = f'\n\t\t(name "{_escape_net_name(name)}")' if name else ''
    holes_str = ''.join('\n\t\t(polygon\n\t\t\t(pts\n\t\t\t\t' + ' '.join(f'(xy {x:.6f} {y:.6f})' for x, y in ring)
                        + '\n\t\t\t)\n\t\t)' for ring in holes)

    return f'''	(zone
		{net_lines}
		(layer "{layer}")
		(uuid "{uuid.uuid4()}"){name_str}
		(hatch edge 0.5){priority_str}
		{connect_pads_str}
		(min_thickness {min_thickness}){extra_zone_props}
		{fill_block}
		(polygon
			(pts
				{pts_str}
			)
		){holes_str}
	)'''


def npth_slot_keepout_polygons(pcb_data, dilate: float,
                               arc_segments: int = 32) -> List[Tuple[str, List[Tuple[float, float]]]]:
    """[(ref, polygon_points)] outlining every NPTH SLOT (oval-drill) hole's
    capsule dilated by ``dilate`` mm (#448).

    KiCad's DRC edge provider treats milled NPTH slots as board edge
    (copper_edge_clearance), but its zone FILLER pulls fill back from them at
    only the hole clearance -- so a plane zone poured over a slotted footprint
    (keyboard switches, USB shields) self-flags against the board's edge rule.
    These polygons back copper_pour keepout rule areas that make the filler
    honor the edge clearance. Round NPTH drills are excluded: KiCad grades
    those under hole_clearance, which the filler already honors.

    ``dilate`` should be the board's effective copper-to-edge clearance. A
    small sagitta allowance for the inscribed arc polygons is added here so
    the chord error cannot re-expose sub-clearance fill.
    """
    import math as _math
    from kicad_parser import pad_drill_capsule
    dilate = dilate + 0.01  # inscribed-polygon sagitta allowance
    out = []
    for fp in pcb_data.footprints.values():
        for pad in fp.pads:
            if getattr(pad, 'pad_type', '') != 'np_thru_hole' or pad.drill <= 0:
                continue
            (x1, y1), (x2, y2), r = pad_drill_capsule(pad)
            if _math.hypot(x2 - x1, y2 - y1) <= 1e-9:
                continue  # round drill: not part of the milled edge
            rr = r + dilate
            a0 = _math.atan2(y2 - y1, x2 - x1)
            pts = []
            for i in range(arc_segments + 1):  # cap around (x2, y2)
                ang = a0 - _math.pi / 2 + _math.pi * i / arc_segments
                pts.append((x2 + rr * _math.cos(ang), y2 + rr * _math.sin(ang)))
            for i in range(arc_segments + 1):  # cap around (x1, y1)
                ang = a0 + _math.pi / 2 + _math.pi * i / arc_segments
                pts.append((x1 + rr * _math.cos(ang), y1 + rr * _math.sin(ang)))
            ref = f"{pad.component_ref}.{pad.pad_number}".rstrip('.')
            # Index into the name: split keyboards repeat footprint refs
            # (two SW25 halves), and rule-area names must be unique.
            out.append((f"{ref}-{len(out)}", pts))
    return out


#: The five keep-out flags of a KiCad rule area, in the order KiCad writes them.
RULE_AREA_FLAGS = ('tracks', 'vias', 'pads', 'copperpour', 'footprints')


def generate_rule_area_sexpr(layers: List[str],
                             polygon_points: List[Tuple[float, float]],
                             name: str,
                             not_allowed=('tracks', 'vias', 'copperpour'),
                             use_net_name: bool = False) -> str:
    """A KiCad keep-out rule area: `(zone ... (keepout ...))` on `layers`,
    forbidding each RULE_AREA_FLAGS member in `not_allowed` and allowing the
    rest. The parser reads it back into ``board_info.keepouts``, which the
    router stamps (`add_rule_area_keepout_obstacles`) and placement grades.
    use_net_name=True emits the KiCad 10 net header (same switch as
    generate_zone_sexpr)."""
    bad = set(not_allowed)
    unknown = bad - set(RULE_AREA_FLAGS)
    if unknown:
        raise ValueError(f"unknown rule-area flag(s): {sorted(unknown)}")
    pts_str = " ".join(f"(xy {x:.6f} {y:.6f})" for x, y in polygon_points)
    layers_str = " ".join(f'"{l}"' for l in layers)
    net_lines = '(net "")' if use_net_name else '(net 0)\n\t\t(net_name "")'
    flags = "\n".join(f"\t\t\t({k} {'not_allowed' if k in bad else 'allowed'})"
                      for k in RULE_AREA_FLAGS)
    return f'''	(zone
		{net_lines}
		(layers {layers_str})
		(uuid "{uuid.uuid4()}")
		(name "{name}")
		(hatch edge 0.5)
		(connect_pads
			(clearance 0)
		)
		(min_thickness 0.25)
		(keepout
{flags}
		)
		(fill
			(thermal_gap 0.5)
			(thermal_bridge_width 0.5)
		)
		(polygon
			(pts
				{pts_str}
			)
		)
	)'''


def generate_keepout_zone_sexpr(layers: List[str],
                                polygon_points: List[Tuple[float, float]],
                                name: str,
                                use_net_name: bool = False) -> str:
    """Rule-area zone blocking only copper POUR (tracks/vias/pads stay
    allowed -- the router enforces its own clearances). Used for the NPTH
    slot edge keepouts (#448). use_net_name=True emits the KiCad 10 net
    header (same switch as generate_zone_sexpr)."""
    return generate_rule_area_sexpr(layers, polygon_points, name,
                                    not_allowed=('copperpour',),
                                    use_net_name=use_net_name)


def add_tracks_to_pcb(input_path: str, output_path: str, tracks: List[Dict],
                      net_id_to_name: Dict[int, str] = None) -> bool:
    """
    Add track segments to a PCB file.

    Args:
        input_path: Path to original .kicad_pcb file
        output_path: Path for output file
        tracks: List of track dicts with keys: start, end, width, layer, net_id
        net_id_to_name: For KiCad 10, mapping of synthetic net IDs to net names

    Returns:
        True if successful
    """
    with open(input_path, 'r', encoding='utf-8') as f:
        content = f.read()

    # Match the input board's net-token format (see add_tracks_and_vias_to_pcb):
    # name-only refs only for name-net boards, numeric (net <id>) for KiCad 9.
    from kicad_parser import board_uses_name_nets, detect_kicad_version, extract_nets
    if board_uses_name_nets(content):
        if net_id_to_name is None:
            nets, _ = extract_nets(content, detect_kicad_version(content))
            net_id_to_name = {nid: n.name for nid, n in nets.items()}
    else:
        net_id_to_name = None

    # Move text from copper layers to silkscreen (prevents routing interference)
    content = move_copper_text_to_silkscreen(content)
    # Move copper logos/artwork to silkscreen too (net-less copper graphics would
    # otherwise short against routed/poured copper).
    content = move_copper_graphics_to_silkscreen(content)
    content = strip_zero_length_edge_cuts(content)

    # Generate segment S-expressions
    segments = []
    for track in tracks:
        track_net_name = net_id_to_name.get(track['net_id']) if net_id_to_name else None
        seg = generate_segment_sexpr(
            track['start'],
            track['end'],
            track['width'],
            track['layer'],
            track['net_id'],
            net_name=track_net_name
        )
        segments.append(seg)

    routing_text = '\n'.join(segments)

    if not routing_text.strip():
        print("Warning: No routing elements to add")
        with open(output_path, 'w', encoding='utf-8') as f:
            f.write(content)
        return True

    # Find the last closing parenthesis
    last_paren = content.rfind(')')

    if last_paren == -1:
        print("Error: Could not find closing parenthesis in PCB file")
        return False

    # Insert routing before the final closing paren
    write_with(output_path, content, '\n' + routing_text + '\n')
    return True


def write_with(path: str, content: str, added: str = '') -> None:
    """The board's text CONTENT, with ADDED before its last paren, as the file PATH: a few megabytes at a time. (Glued together and encoded at once a text of 60 MB, two bytes a
    character where one of them asks for two, stood in memory five times)"""
    end, step = content.rfind(')') if added else len(content), 1 << 22
    with open(path, 'w', encoding='utf-8') as f:
        for text, a, b in ((content, 0, end), (added, 0, len(added)), (content, end, len(content))):
            for i in range(a, b, step):
                f.write(text[i:min(b, i + step)])


def add_tracks_and_vias_to_pcb(input_path: str, output_path: str,
                               tracks: List[Dict], vias: List[Dict] = None,
                               remove_vias: List[Dict] = None,
                               net_id_to_name: Dict[int, str] = None,
                               add_teardrops: bool = False) -> bool:
    """
    Add track segments and vias to a PCB file, optionally removing existing vias.

    Args:
        input_path: Path to original .kicad_pcb file
        output_path: Path for output file
        tracks: List of track dicts with keys: start, end, width, layer, net_id
        vias: List of via dicts with keys: x, y, size, drill, layers, net_id;
            optionally free, and the two protection keys (#749 A):
            tenting_attrs (the via's own parsed spec) and
            inherit_when_unspecified (True for a via that ALREADY EXISTED, so
            one carrying no spec keeps inheriting the board's `(setup ...)`
            rather than gaining a token). A via with neither key is new copper
            and gets no token, so it inherits the board's `(setup ...)` --
            unless #962's Type VII stamp already set its `tenting_attrs`. See
            docs/api-kicad-writer.md.
        remove_vias: List of via dicts with keys: x, y (position to match for removal)
        add_teardrops: Add teardrop settings to every pad and via in the output.
            Here rather than in each fanout main() so bga_fanout and qfn_fanout
            share one implementation with the other writers (#489 §9).

    Returns:
        True if successful
    """
    # Seed the output's sibling .kicad_pro before the board exists (#513 item
    # 12): a kill between this write and the post-write floor writeback must
    # not strand the DRC floor (stock-netclass fallback, the #441/#338 class).
    from fix_kicad_drc_settings import seed_project_for_output
    seed_project_for_output(output_path, input_path)
    with open(input_path, 'r', encoding='utf-8') as f:
        content = f.read()

    # Keep the output's net-token format consistent with the input board. Only
    # emit name-only (net "name") refs when the board actually uses them; for a
    # KiCad 9 numeric board write (net <id>) and IGNORE any name map the caller
    # passed (the fanout tools pass one unconditionally - issue #80 fix went the
    # other way and injected KiCad-10 name nets into KiCad-9 boards, producing a
    # hybrid file KiCad 9 reads as net-less).
    from kicad_parser import board_uses_name_nets, detect_kicad_version, extract_nets
    if board_uses_name_nets(content):
        if net_id_to_name is None:
            nets, _ = extract_nets(content, detect_kicad_version(content))
            net_id_to_name = {nid: n.name for nid, n in nets.items()}
    else:
        net_id_to_name = None

    # Move text from copper layers to silkscreen (prevents routing interference)
    content = move_copper_text_to_silkscreen(content)
    # Move copper logos/artwork to silkscreen too (net-less copper graphics would
    # otherwise short against routed/poured copper).
    content = move_copper_graphics_to_silkscreen(content)
    content = strip_zero_length_edge_cuts(content)

    # Remove existing vias if specified
    if remove_vias:
        import re

        # #369 A9: match ANY numeric spelling of the coordinate. Our own writer
        # emits %.6f WITH trailing zeros ("104.140000") while the old
        # zero-stripped pattern only matched KiCad-normalized short forms
        # ("104.14"), so a re-run's stale-via removal silently no-op'd on this
        # tool's own previous output (bga_fanout --check-for-previous) and the
        # stale via shipped under the pad.
        def _num_pat(v):
            s = f"{v:.6f}".rstrip('0').rstrip('.')
            if '.' in s:
                return re.escape(s) + '0*'
            return re.escape(s) + r'(?:\.0+)?'

        removed_count = 0
        for via_to_remove in remove_vias:
            x, y = via_to_remove['x'], via_to_remove['y']
            want_net = via_to_remove.get('net_id')
            # #1438: KiCad writes the via TYPE as a bare keyword after the
            # head -- `(via blind`, `(via buried`, `(via micro` -- so a
            # head-then-newline pattern left every non-through via in place.
            pattern = re.compile(
                r'\t\(via(?:[ \t]+(?:blind|buried|micro|through))?[ \t]*\r?\n'
                rf'\s*\(at\s+{_num_pat(x)}\s+{_num_pat(y)}\)[\s\S]*?\n\t\)')
            for m in pattern.finditer(content):
                block = m.group(0)
                # Net gate (was net-blind): never delete a DIFFERENT net's via
                # that happens to sit at the requested position. Soft -- if the
                # block's net can't be determined, keep the old match-by-
                # position behavior.
                if want_net is not None:
                    nm = re.search(r'\(net\s+(\d+)\)', block)
                    if nm is not None and int(nm.group(1)) != want_net:
                        continue
                    if nm is None and net_id_to_name:
                        nn = re.search(r'\(net\s+"((?:[^"\\]|\\.)*)"\)', block)
                        want_name = net_id_to_name.get(want_net)
                        if nn is not None and want_name is not None \
                                and _unescape_kicad_string(nn.group(1)) != want_name:
                            continue
                # Remove exactly this one block: the old re.sub removed EVERY
                # match at the position while counting a single removal.
                content = content[:m.start()] + content[m.end():]
                removed_count += 1
                break
        if removed_count > 0:
            print(f"  Removed {removed_count} vias from file")

    elements = []

    # Generate segment S-expressions
    for track in tracks:
        track_net_name = net_id_to_name.get(track['net_id']) if net_id_to_name else None
        seg = generate_segment_sexpr(
            track['start'],
            track['end'],
            track['width'],
            track['layer'],
            track['net_id'],
            net_name=track_net_name
        )
        elements.append(seg)

    # Generate via S-expressions
    if vias:
        _file_version = detect_kicad_version(content)   # the `(free ...)` spelling
        for via in vias:
            # #749 A: this writer had NO tenting_attrs parameter at all, and it
            # also takes remove_vias -- so a via removed and re-added round-trips
            # through here and comes back re-stamped. Which behaviour is right
            # depends on the caller, so the via dict carries the answer:
            #
            #   fanout / route_planes  -> new copper, no keys: no token, the
            #                              via inherits the board's setup
            #   route.py's #666 re-emit -> PRE-EXISTING copper the written file
            #                              lost, so its own spec, and inherit
            #                              when it had none
            #
            # `inherit_when_unspecified` no longer changes the output (#741: an
            # empty spec emits nothing either way); it records that the via
            # ALREADY EXISTED. {} is what Via.tenting_attrs holds for a via that
            # inherits the board's `(setup ...)`.
            # A via this call ADDS carries no spec and so emits no token: it
            # INHERITS the board's `(setup ...)` policy, which is what pcbnew
            # does for a via the GUI adds and what KiCad does for one the user
            # places. Copying the board's PREVAILING per-via spec onto it (the
            # #489 s8 rule) is retired -- measured over 886 corpus boards, a
            # prevailing spec never once disagreed with the board's own setup,
            # so it only ever wrote a redundant token that turned an inheriting
            # via into an override. Worse, the tool then read its OWN stamps
            # back as "the board's convention" on the next run.
            existing = bool(via.get('inherit_when_unspecified'))
            attrs = via.get('tenting_attrs')
            v = generate_via_sexpr(
                via['x'],
                via['y'],
                via['size'],
                via['drill'],
                via['layers'],
                via['net_id'],
                via.get('free', False),
                # #749 D: the ONE resolver, so a no-net via does not fall to the
                # numeric dialect on a name-net board (net 0 is missing from
                # that board's map).
                net_name=via_net_name(via['net_id'], net_id_to_name),
                tenting_attrs=attrs,
                inherit_when_unspecified=existing,
                # A re-emitted blind/micro via keeps its type word.
                via_type=via.get('via_type'),
                file_version=_file_version,
            )
            elements.append(v)

    routing_text = '\n'.join(elements)

    # Teardrops on pads, if asked (#489 §9). Pads are never ADDED here, so this
    # runs on the input text; the VIA pass waits until the new copper is in.
    if add_teardrops:
        print("Adding teardrop settings to pads and vias...")
        content, _td = add_teardrops_to_pads(content)
        print(f"  Added teardrops to {_td} pads" if _td
              else "  All pads already have teardrop settings")

    def _finish(text: str) -> str:
        # Via teardrops LAST so THIS run's vias get them too -- for a fanout that
        # is the whole point (a 0.1mm trace meeting a 0.25mm via pad).
        if not add_teardrops:
            return text
        text, _vtd = add_teardrops_to_vias(text)
        print(f"  Added teardrops to {_vtd} vias" if _vtd
              else "  No vias needed teardrops (none present, or all already set)")
        return text

    if not routing_text.strip():
        print("Warning: No routing elements to add")
        with open(output_path, 'w', encoding='utf-8') as f:
            f.write(_finish(content))
        return True

    # Find the last closing parenthesis
    last_paren = content.rfind(')')

    if last_paren == -1:
        print("Error: Could not find closing parenthesis in PCB file")
        return False

    # Insert routing before the final closing paren
    new_content = content[:last_paren] + '\n' + routing_text + '\n' + content[last_paren:]

    # Write output file
    with open(output_path, 'w', encoding='utf-8') as f:
        f.write(_finish(new_content))

    return True


def modify_segment_layers(content: str, segment_mods: List[Dict],
                          unapplied_out: List[Dict] = None) -> Tuple[str, int]:
    """
    Modify the layer of existing segments in the KiCad PCB content.

    Args:
        content: KiCad PCB file content
        segment_mods: List of dicts with keys:
            - start: (x, y) tuple
            - end: (x, y) tuple
            - net_id: int
            - old_layer: str (optional, for verification)
            - new_layer: str
            - new_width: float (optional; the destination layer's width)

    Returns:
        (modified_content, count_of_modified_segments)
    """
    if not segment_mods:
        return content, 0

    # Build a lookup for segment modifications
    def coord_key(x, y):
        return (round(x, POSITION_DECIMALS), round(y, POSITION_DECIMALS))

    # Per-net lookups: KiCad 9 segments carry a numeric net id, KiCad 10 segments
    # carry the net NAME, so index mods under both. Values are LISTS in append
    # order so chained swaps resolve to the final layer (last mod wins per net).
    mod_lookup_by_id = {}
    mod_lookup_by_name = {}
    # Coordinate-only fallback (net changed between mod recording and writing,
    # e.g. target swaps reassigned the stub's net).
    mod_lookup_by_coords = {}
    for mod in segment_mods:
        # #340 reuse-connector bookkeeping (an added NEW segment, emitted via
        # the all_swap_segments channel) rides in segment_mods for revert only;
        # it is not a file-text layer change, so skip it here.
        if 'start' not in mod:
            continue
        start_key = coord_key(mod['start'][0], mod['start'][1])
        end_key = coord_key(mod['end'][0], mod['end'][1])
        # Also store reverse order since segment endpoints can be swapped
        for ckey in ((start_key, end_key), (end_key, start_key)):
            mod_lookup_by_id.setdefault(ckey + (mod['net_id'],), []).append(mod)
            if mod.get('net_name'):
                mod_lookup_by_name.setdefault(ckey + (mod['net_name'],), []).append(mod)
            mod_lookup_by_coords.setdefault(ckey, []).append(mod)

    count = 0

    # Pattern to match segment blocks - handle both KiCad 9 (net <id>) and
    # KiCad 10 (net "name"). (locked yes) is optional at the same two spots the
    # parser's segment patterns allow it (#150 / #369 A7): without it a LOCKED
    # segment silently never matched, the mod no-op'd, and the in-memory model
    # said the copper moved layers while the file kept it on the old one.
    segment_pattern = re.compile(
        r'(\(segment\s*\n?\s*'
        r'\(start\s+([\d.-]+)\s+([\d.-]+)\)\s*\n?\s*'
        r'\(end\s+([\d.-]+)\s+([\d.-]+)\)\s*\n?\s*'
        r'\(width\s+[\d.]+\)\s*\n?\s*'
        r'(?:\(locked\s+yes\)\s*\n?\s*)?'
        r'\(layer\s+")([^"]+)("\)\s*\n?\s*'
        r'(?:\(locked\s+yes\)\s*\n?\s*)?'
        r'\(net\s+(?:(\d+)|"((?:[^"\\]|\\.)*)")\))',
        re.MULTILINE
    )

    def replace_layer(match):
        nonlocal count
        full_match = match.group(0)
        start_x = float(match.group(2))
        start_y = float(match.group(3))
        end_x = float(match.group(4))
        end_y = float(match.group(5))
        layer = match.group(6)
        net_id = int(match.group(8)) if match.group(8) else None
        # KiCad 10: (net "name") -- unescape the raw file text before the
        # name lookup, or backslash-named nets fall to the coordinate-only
        # fallback (ambiguous on stacked identical-geometry stubs, #264).
        net_name = _unescape_kicad_string(match.group(9)) if match.group(9) else None

        start_key = coord_key(start_x, start_y)
        end_key = coord_key(end_x, end_y)
        coord_only_key = (start_key, end_key)

        # First try an exact per-net match (numeric id for KiCad 9 files, net
        # name for KiCad 10 files). Take the LAST mod so chained swaps land on
        # the final layer. Matching by net matters: two nets can carry
        # identical-geometry stub segments (stacked fanout escapes), and the
        # coordinate-only fallback then applies one net's mod to the other's
        # segment, leaving copper on the wrong layer mid-run (issue #264).
        mods = None
        if net_id is not None:
            mods = mod_lookup_by_id.get(coord_only_key + (net_id,))
        if mods is None and net_name is not None:
            mods = mod_lookup_by_name.get(coord_only_key + (net_name,))
        # Prefer a mod whose old_layer IS this block's current layer. A mod
        # says "the copper on old_layer moves to new_layer", so old_layer is
        # part of its identity -- taking mods[-1] blindly mis-assigns when ONE
        # net owns twin segments of identical geometry on different layers
        # (the #264 ambiguity, which is not limited to twins of DIFFERENT
        # nets). cynthion shipped the failure this guards: VCCRAM's stub
        # (138.425,92.1)-(138.5,92.1) stayed In1.Cu in the file while pcb_data
        # moved it to In3.Cu, leaving a 0.075mm In1 sliver between two In3
        # segments with NO via -- a broken track plus stray copper.
        mod = None
        chain = []
        if mods and any(m.get('old_layer') for m in mods):
            # FOLLOW THE CHAIN from THIS block's current layer: repeatedly take
            # the mod whose old_layer is where the copper currently sits. That
            # satisfies both cases at once -- chained swaps on one segment
            # (In1->In2->B lands on B) and twin disambiguation (a twin already
            # on In3 has no In3-rooted mod, so it is left alone).
            cur = layer
            seen = {layer}
            while True:
                cands = [m for m in mods if m.get('old_layer') == cur]
                if not cands:
                    break
                step = cands[-1]
                chain.append(step)
                nxt = step['new_layer']
                if nxt in seen:      # cycle guard (a true A<->B swap)
                    cur = nxt
                    break
                seen.add(nxt)
                cur = nxt
            if chain:
                mod = dict(chain[-1])
                mod['new_layer'] = cur
                # The width of the LAST re-width in the chain is the one the
                # copper ends at; a chain without one keeps the file width.
                _ws = [m['new_width'] for m in chain if 'new_width' in m]
                mod.pop('new_width', None)
                if _ws:
                    mod['new_width'] = _ws[-1]
        elif mods:
            # No old_layer recorded anywhere -> legacy "last mod wins".
            mod = mods[-1]
        # Fallback: coordinate match with the net left unmatched (the net was
        # reassigned between recording and writing, e.g. by target swaps). Only
        # accept mods whose old_layer equals THIS segment's current layer, so a
        # twin segment of another net (different layer) never steals the mod.
        if mod is None and coord_only_key in mod_lookup_by_coords:
            cands = [m for m in mod_lookup_by_coords[coord_only_key]
                     if m.get('old_layer') == layer]
            mod = cands[-1] if cands else None

        if mod:
            new_layer = mod['new_layer']
            # Credit every mod the chain consumed (mod itself may be a
            # synthesized end-of-chain dict). Satisfied either way: a layer
            # that already reads correctly needs no edit.
            for _m in (chain or [mod]):
                satisfied.add(id(_m))
            out = full_match
            if 'new_width' in mod:
                # A layer move under per-layer width rules re-widths the copper
                # (stub_layer_switching.relayer_width); the file must agree.
                _wm = re.search(r'[(]width\s+([0-9.]+)[)]', full_match)
                w_new = f"{mod['new_width']:.6f}".rstrip('0').rstrip('.')
                if _wm and _wm.group(1) != w_new:
                    out = out[:_wm.start(1)] + w_new + out[_wm.end(1):]
            if layer != new_layer:
                count += 1
                # Replace the layer in the match
                out = out.replace(f'(layer "{layer}")', f'(layer "{new_layer}")')
            return out
        return full_match

    satisfied = set()
    result = segment_pattern.sub(replace_layer, content)
    # A mod that matched NO block in the file is the dangerous case: the
    # in-memory board already moved the copper (stub_layer_switching mutates
    # seg.layer at decision time), so a silent miss ships a file that
    # disagrees with pcb_data -- exactly the break cynthion shipped. Surface
    # it; the FILE_LEDGER only catches it when that audit is enabled.
    if unapplied_out is not None:
        unapplied_out.extend(m for m in segment_mods
                             if 'start' in m and id(m) not in satisfied)
    return result, count


# #1439: a locked segment is spelled `(segment locked (start ...` (bare head,
# older files) or with a `(locked)` / `(locked yes)` child after `(width ...)`.
# The swap's head pattern allowed neither, so locked copper silently kept its
# old net. Same forms kicad_parser accepts.
_SEG_LOCK_HEAD = r'(?:\s+locked)?'
_SEG_LOCK_CHILD = r'(?:\(locked(?:\s+(?:yes|no|true|false))?\s*\)\s+)?'


def swap_segment_nets_at_positions(content: str, positions: set,
                                   old_net_id: int, new_net_id: int,
                                   layer: str = None,
                                   old_net_name: str = None,
                                   new_net_name: str = None) -> Tuple[str, int]:
    """
    Swap net IDs of segments that have endpoints at the given positions.

    Args:
        content: KiCad file content
        positions: Set of position keys to match
        old_net_id: Net ID to replace
        new_net_id: Net ID to replace with
        layer: Optional layer name to filter segments. When specified, only segments
               on this layer are swapped. This prevents incorrectly swapping
               stubs that share XY coordinates but are on different layers.
        old_net_name: For KiCad 10, the net name to match/replace
        new_net_name: For KiCad 10, the replacement net name

    Returns (modified_content, count_of_swapped_segments).
    """
    use_names = old_net_name is not None and new_net_name is not None

    if use_names:
        # KiCad 10: match (net "name")
        segment_pattern = r'\(segment' + _SEG_LOCK_HEAD + r'\s+\(start\s+([\d.-]+)\s+([\d.-]+)\)\s+\(end\s+([\d.-]+)\s+([\d.-]+)\)\s+\(width[^)]*\)\s+' + _SEG_LOCK_CHILD + r'\(layer\s+"?([^")]+)"?\).*?\(net\s+"((?:[^"\\]|\\.)*)"\)'
    else:
        # KiCad 9: match (net <id>)
        segment_pattern = r'\(segment' + _SEG_LOCK_HEAD + r'\s+\(start\s+([\d.-]+)\s+([\d.-]+)\)\s+\(end\s+([\d.-]+)\s+([\d.-]+)\)\s+\(width[^)]*\)\s+' + _SEG_LOCK_CHILD + r'\(layer\s+"?([^")]+)"?\).*?\(net\s+(\d+)\)'

    count = 0

    def replace_net(match):
        nonlocal count
        start_x, start_y = float(match.group(1)), float(match.group(2))
        end_x, end_y = float(match.group(3)), float(match.group(4))
        seg_layer = match.group(5)

        start_key = pos_key(start_x, start_y)
        end_key = pos_key(end_x, end_y)

        # Check if this segment has endpoints in our position set and correct net
        if use_names:
            # group(6) is the RAW escaped file text; the caller's names are the
            # parser's unescaped display names (#312/#264 escaping family --
            # without this, backslash-named nets silently evade the swap).
            raw_net = match.group(6)
            matches_net = _unescape_kicad_string(raw_net) == old_net_name
        else:
            seg_net_id = int(match.group(6))
            matches_net = seg_net_id == old_net_id

        if matches_net and (start_key in positions or end_key in positions):
            if layer is None or seg_layer == layer:
                count += 1
                if use_names:
                    # Replace the raw token as it appears in the file; write the
                    # new name RE-ESCAPED or a backslash name ships under-escaped.
                    return match.group(0).replace(
                        f'(net "{raw_net}")',
                        f'(net "{_escape_net_name(new_net_name)}")')
                else:
                    return match.group(0).replace(f'(net {old_net_id})', f'(net {new_net_id})')
        return match.group(0)

    result = re.sub(segment_pattern, replace_net, content, flags=re.DOTALL)
    return result, count


def _sexpr_block_end(content: str, start: int) -> int:
    """Index just past the balanced s-expression opening at ``start``.

    Quote-aware AND escape-aware (#1440): KiCad writes a quote inside a
    string as ``\\"``, and a scan that took that quote as the closing
    delimiter flipped in/out of string state for the rest of the block, so a
    ``(`` in such a net name swallowed the NEXT block into this one. Returns
    ``len(content)`` when the block never closes.
    """
    n = len(content)
    depth = 0
    in_str = False
    esc = False
    k = start
    while k < n:
        ch = content[k]
        if in_str:
            if esc:
                esc = False
            elif ch == '\\':
                esc = True
            elif ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
        elif ch == '(':
            depth += 1
        elif ch == ')':
            depth -= 1
            if depth == 0:
                return k + 1
        k += 1
    return n


def assert_balanced_sexpr(text: str, label: str = 'board'):
    """#523 backstop: refuse to write a structurally broken board.

    Quote-aware paren balance of the full text must be exactly zero; a text
    transform that ate or duplicated a paren otherwise ships a file KiCad
    cannot load while check_drc/check_connected (text parsers) grade it
    normally -- the worst kind of corruption, invisible to our own checkers.
    Raises ValueError; callers must NOT catch-and-continue.
    """
    depth = 0
    in_str = False
    esc = False
    for ch in text:
        if in_str:
            if esc:
                esc = False
            elif ch == '\\':
                esc = True
            elif ch == '"':
                in_str = False
            continue
        if ch == '"':
            in_str = True
        elif ch == '(':
            depth += 1
        elif ch == ')':
            depth -= 1
    if depth != 0 or in_str:
        raise ValueError(
            f"{label}: refusing to write structurally broken s-expression "
            f"(paren depth {depth}, in_string={in_str}) -- a text transform "
            f"corrupted the board (#523)")


def match_stack_members(targets, items, strict_width: bool = False):
    """Which ``items`` a strip list removes: ``targets`` and ``items`` are
    ``(span_key, width)`` rows (``items`` in board / file order). Returns
    ``(item indices to remove, target indices left unmatched)``.

    COUNTED, never a set (#318): a span carrying N same-net segments with K
    of them listed loses exactly K. Within a span the EXACT width is taken
    first (#1556): a same-span stack whose widths differ -- a 0.0762 fanout
    connector under a 0.1 route connector -- loses the member that was
    listed, not whichever comes first in the file. Taking the first left the
    keeper's twin on the board and removed the keeper, and a later
    board-vs-file reconcile then removed the twin too, opening the joint.
    Only a target whose width matches no member of its span falls back to the
    first free member (``strict_width`` refuses that and reports it
    unmatched instead, for a caller that strips one member of a stack it
    chose by width, #162).
    """
    def _w(w):
        return None if w is None else round(float(w), 4)

    by_span = {}
    for i, (k, _w_) in enumerate(items):
        by_span.setdefault(k, []).append(i)
    taken = set()
    pending = []
    for t, (k, w) in enumerate(targets):
        hit = next((i for i in by_span.get(k, ())
                    if i not in taken and _w(items[i][1]) == _w(w)), None)
        if hit is None:
            pending.append(t)
        else:
            taken.add(hit)
    unmatched = []
    for t in pending:
        hit = None if strict_width else next(
            (i for i in by_span.get(targets[t][0], ()) if i not in taken), None)
        if hit is None:
            unmatched.append(t)
        else:
            taken.add(hit)
    return taken, unmatched


def whole_arcs(want, arcs) -> Tuple[List[int], List]:
    """Which ARC tracks a strip list takes. The parser hands an arc over as its
    chords (Segment.arc), and a rip or a pass lists those, but the board has
    one item: it goes when EVERY chord of it is listed, and stays when only
    some are. ``want``: ``{span key: how many}`` of the listed chords the
    straight tracks did not match; ``arcs``: ``(index, its chords' keys)`` of
    each arc of the board. Returns ``(indices to take out, the keys they
    account for)``.
    Shared by the file's strip and the plugin's live one."""
    from collections import Counter
    left, take, met = Counter(want), [], []
    for i, keys in arcs if left else ():
        need = Counter(keys)
        if need and all(left[k] >= n for k, n in need.items()):
            left -= need
            take.append(i)
            met += keys
    return take, met


def set_track_widths(content: str, widths: Dict[str, float]) -> Tuple[str, set]:
    """Give the tracks and arc tracks named by uuid ({uuid: mm}) that width
    where they stand: (the content, the uuids changed). The rest of the block --
    its uuid, and with it its place in a group, its arc, its lock, a solder-mask
    opening -- stays. A uuid that is on no block, or on more than one, is left
    alone and not among those returned."""
    from kicad_parser import _track_blocks
    where = {}
    for _kind, at, block in _track_blocks(content)[0] if widths else ():
        m = _TRACK_UUID_RE.search(block)
        if m and m.group(1) in widths:
            where.setdefault(m.group(1), []).append((at, block))
    out, pos, done = [], 0, set()
    for (at, block), u in sorted((bs[0], u) for u, bs in where.items() if len(bs) == 1):
        new, n = _TRACK_WIDTH_RE.subn(f'(width {widths[u]})', block, count=1)
        if n:
            out += [content[pos:at], new]
            pos = at + len(block)
            done.add(u)
    return ''.join(out) + content[pos:], done


def remove_segments_from_content(content: str, segments: List,
                                 net_id_to_name: Dict = None,
                                 unmatched_out: List = None,
                                 match_width: bool = False) -> Tuple[str, int]:
    """Delete whole ``(segment ...)`` blocks matching the given segments, and
    the ``(arc ...)`` tracks all of whose chords are among them (`whole_arcs`).

    Used by the dead-end sweep (issue #84) to strip original input-file copper
    that prune_dead_end_segments flagged as a dead end -- copper the writer would
    otherwise carry into the output verbatim. A segment is matched by its
    unordered endpoint pair plus layer and net, preferring a block of the
    target's own width when the span carries several (``match_stack_members``,
    #1556). The whole block (including its trailing uuid) is removed, not just
    the net token.

    Pass ``net_id_to_name`` whenever the file references nets by name
    (``kicad_parser.board_uses_name_nets``), whatever its version stamp: a
    ``(net "name")`` block matches a target only through the map, so a
    pre-KiCad-10 file with name refs matched nothing without it (#1312).

    ``match_width`` makes the width REQUIRED rather than preferred: a target
    whose width matches no block of its span is left unmatched (#162).

    Returns ``(modified_content, count_removed)``: how many of ``segments``
    left the file, the chords of an arc counted one by one, as they are listed.
    """
    if not segments:
        return content, 0

    # Net tokens are resolved PER BLOCK, in whichever dialect that block
    # uses -- never from a file-level gate. The #369 A1 gate (match by the
    # format the file "uses") still assumed a HOMOGENEOUS file; a MIXED-
    # dialect board -- which this repo's own chain produces (#748/#749:
    # segments `(net 6)` beside name-ref pads) -- reads as name-style, so
    # every numeric segment block silently evaded the strip. Measured on
    # the #622 bench: a force-rerouted net's stale input diagonal shipped
    # verbatim and CROSSED the net routed into its vacated corridor (a
    # hard short at (128.6, 64.2), the route.py same-call-shorts class).
    # Both a numeric and a name ref now canonicalize to the same key.
    def _canon(nid):
        return net_id_to_name.get(nid, nid) if net_id_to_name else nid

    # The lock is part of the key: a strip target the model holds unlocked
    # matches only an unlocked block. Without it a locked track and an
    # unlocked same-width copy stacked on it share one key, and a pass that
    # chose the COPY (the strict collapse, which spares locked copper) took
    # whichever block came first in the file -- the locked original, which
    # the input carries before any copy a run appends (#1261 contract).
    def seg_key(p1, p2, layer, net_token, locked):
        return (frozenset((p1, p2)), layer, net_token, bool(locked))

    targets = [(seg_key(pos_key(s.start_x, s.start_y),
                        pos_key(s.end_x, s.end_y), s.layer, _canon(s.net_id),
                        getattr(s, 'locked', False)),
                getattr(s, 'width', None))
               for s in segments]

    start_re = re.compile(r'\(start\s+([\d.-]+)\s+([\d.-]+)\)')
    end_re = re.compile(r'\(end\s+([\d.-]+)\s+([\d.-]+)\)')
    # Singular, or KiCad 9's mask-exposed (layers "F.Cu" "F.Mask"), which the
    # parser models on its copper layer (#1158) -- so the strip must find it.
    layer_re = re.compile(r'\(layer\s+"?([^")]+)"?\)|\(layers\s+"([^"]+\.Cu)"')
    net_name_re = re.compile(r'\(net\s+"((?:[^"\\]|\\.)*)"\)')
    net_id_re = re.compile(r'\(net\s+(\d+)\)')
    width_re = re.compile(r'\(width\s+([\d.]+)\)')

    # Scan top-level (segment ...) blocks with a quote-aware paren matcher. A
    # plain nested-paren regex breaks on KiCad v10 auto-net names that contain
    # parentheses, e.g. (net "Net-(R2-Pad1)") -- the inner parens are inside a
    # string and must not count toward block nesting.
    spans = []                 # (j, k) of every segment block, file order
    items = []                 # (span_key or None, width) per block
    pos = 0
    while True:
        j = content.find('(segment', pos)
        if j < 0:
            break
        k = _sexpr_block_end(content, j)
        block = content[j:k]
        ms, me, ml = start_re.search(block), end_re.search(block), layer_re.search(block)
        key = None
        mw = None
        if ms and me and ml:
            mn = net_name_re.search(block)
            if mn:
                # The file stores the ESCAPED name (backslash doubled, quote
                # backslashed); targets use the parser's unescaped name. Undo
                # the escapes or every backslash-named net silently evades the
                # strip and its stale copper ships (neo6502 /GPIO*\* nets,
                # found by the FILE_LEDGER audit -- #312/#264 family).
                net_token = _unescape_kicad_string(mn.group(1))
            else:
                mi = net_id_re.search(block)
                net_token = _canon(int(mi.group(1))) if mi else None
            mw = width_re.search(block)
            key = seg_key(pos_key(float(ms.group(1)), float(ms.group(2))),
                          pos_key(float(me.group(1)), float(me.group(2))),
                          ml.group(1) or ml.group(2), net_token,
                          _track_locked(block))
        spans.append((j, k))
        items.append((key, float(mw.group(1)) if mw else None))
        pos = k

    gone, unmatched = match_stack_members(targets, items,
                                          strict_width=match_width)
    cuts = [spans[i] for i in gone]
    chords = {}                     # span key -> the listed chords of it
    for t in unmatched:
        if getattr(segments[t], 'arc', 0):
            chords.setdefault(targets[t][0], []).append(t)
    if chords:
        from kicad_parser import _track_blocks, extract_segments
        names = {_escape_net_name(k[2]): k[2] for k in chords if isinstance(k[2], str)}
        arcs = [(j, j + len(block), extract_segments(block, names))
                for kind, j, block in _track_blocks(content)[0] if kind == 'arc']
        take, met = whole_arcs(
            {k: len(ts) for k, ts in chords.items()},
            [(i, [seg_key(pos_key(c.start_x, c.start_y), pos_key(c.end_x, c.end_y),
                          c.layer, _canon(c.net_id), c.locked) for c in its])
             for i, (_j, _k, its) in enumerate(arcs)])
        cuts += [arcs[i][:2] for i in take]
        went = {chords[k].pop() for k in met}
        unmatched = [t for t in unmatched if t not in went]
    out = []
    pos = 0
    for j, k in sorted(cuts):
        out.append(content[pos:j])
        pos = k
    out.append(content[pos:])
    if unmatched_out is not None:
        # Strip targets whose block was NOT found (e.g. its layer/net token in
        # the text only matches after the writer's later transforms). The
        # residual post-transform pass retries EXACTLY these -- passing the
        # full list again would let round 2 consume a same-key KEEPER block
        # that round 1 legitimately left (the counted-multiset guarantee).
        unmatched_out.extend(segments[t] for t in unmatched)
    return ''.join(out), len(targets) - len(unmatched)


def remove_vias_from_content(content: str, vias: List,
                             net_id_to_name: Dict = None,
                             unmatched_out: List = None) -> Tuple[str, int]:
    """Delete whole ``(via ...)`` blocks matching the given vias.

    Via twin of remove_segments_from_content: strips original input-file vias
    of a ripped/re-routed net that are no longer on the final board (#103 rip-
    existing; without this the old via AND its reroute's replacement both ship,
    stacking same-net drill pairs). Matched by position + net token; duplicates
    are interchangeable. ``net_id_to_name`` as for the segment twin: required
    whenever the file has name refs. Returns ``(modified_content,
    count_removed)``.
    """
    if not vias:
        return content, 0

    # Net tokens resolved PER BLOCK in either dialect -- see the segment
    # twin above for the mixed-dialect hole this closes (#748/#749 boards:
    # numeric refs on copper beside name refs elsewhere read as name-style,
    # so every numeric block evaded the strip).
    def _canon(nid):
        return net_id_to_name.get(nid, nid) if net_id_to_name else nid

    # Counted multiset like the segment strip (#318 follow-up): only remove as
    # many blocks per key as were actually strip-listed.
    from collections import Counter
    targets = Counter()
    _v_by_key = {}
    # Keyed on the lock too, as in the segment twin above: an unlocked
    # target never takes a locked via stacked at its position.
    for v in vias:
        _vk = (pos_key(v.x, v.y), _canon(v.net_id),
               bool(getattr(v, 'locked', False)))
        targets[_vk] += 1
        _v_by_key.setdefault(_vk, []).append(v)

    at_re = re.compile(r'\(at\s+([\d.-]+)\s+([\d.-]+)\)')
    net_name_re = re.compile(r'\(net\s+"((?:[^"\\]|\\.)*)"\)')
    net_id_re = re.compile(r'\(net\s+(\d+)\)')

    out = []
    pos = 0
    n = len(content)
    count = 0
    while True:
        j = content.find('(via', pos)
        # skip non-via tokens sharing the prefix: (vias allowed) in rule areas
        while j >= 0 and j + 4 < n and content[j + 4] not in ' \t\r\n(':
            j = content.find('(via', j + 4)
        if j < 0:
            out.append(content[pos:])
            break
        out.append(content[pos:j])
        k = _sexpr_block_end(content, j)
        block = content[j:k]
        ma = at_re.search(block)
        keep = True
        if ma:
            mn = net_name_re.search(block)
            if mn:
                # The file stores the ESCAPED name (backslash doubled, quote
                # backslashed); targets use the parser's unescaped name. Undo
                # the escapes or every backslash-named net silently evades the
                # strip and its stale copper ships (neo6502 /GPIO*\* nets,
                # found by the FILE_LEDGER audit -- #312/#264 family).
                net_token = _unescape_kicad_string(mn.group(1))
            else:
                mi = net_id_re.search(block)
                net_token = _canon(int(mi.group(1))) if mi else None
            _vk = (pos_key(float(ma.group(1)), float(ma.group(2))), net_token,
                   _track_locked(block))
            if targets.get(_vk, 0) > 0:
                targets[_vk] -= 1
                keep = False
                count += 1
        if keep:
            out.append(block)
        pos = k
    if unmatched_out is not None:
        for _vk, n in targets.items():
            if n > 0:
                unmatched_out.extend(_v_by_key[_vk][:n])
    return ''.join(out), count


def swap_via_nets_at_positions(content: str, positions: set,
                               old_net_id: int, new_net_id: int,
                               tolerance: float = 0.02,
                               old_net_name: str = None,
                               new_net_name: str = None) -> Tuple[str, int]:
    """
    Swap net IDs of vias that are at the given positions.

    Uses tolerance-based matching to handle slight coordinate differences
    between vias and segment endpoints (e.g., original vias may be slightly
    off-grid from routed segments).

    Args:
        old_net_name: For KiCad 10, the net name to match/replace
        new_net_name: For KiCad 10, the replacement net name

    Returns (modified_content, count_of_swapped_vias).
    """
    use_names = old_net_name is not None and new_net_name is not None

    if use_names:
        via_pattern = r'\(via\s+\(at\s+([\d.-]+)\s+([\d.-]+)\).*?\(net\s+"((?:[^"\\]|\\.)*)"\)'
    else:
        via_pattern = r'\(via\s+\(at\s+([\d.-]+)\s+([\d.-]+)\).*?\(net\s+(\d+)\)'

    count = 0

    def is_near_any_position(x, y, positions, tol):
        """Check if (x, y) is within tolerance of any position in the set."""
        for px, py in positions:
            if abs(x - px) < tol and abs(y - py) < tol:
                return True
        return False

    def replace_net(match):
        nonlocal count
        via_x, via_y = float(match.group(1)), float(match.group(2))

        if use_names:
            # Raw escaped file text vs unescaped display name (see the
            # segment twin above).
            raw_net = match.group(3)
            matches_net = _unescape_kicad_string(raw_net) == old_net_name
        else:
            via_net_id = int(match.group(3))
            matches_net = via_net_id == old_net_id

        if matches_net and is_near_any_position(via_x, via_y, positions, tolerance):
            count += 1
            if use_names:
                return match.group(0).replace(
                    f'(net "{raw_net}")',
                    f'(net "{_escape_net_name(new_net_name)}")')
            else:
                return match.group(0).replace(f'(net {old_net_id})', f'(net {new_net_id})')
        return match.group(0)

    result = re.sub(via_pattern, replace_net, content, flags=re.DOTALL)
    return result, count


def add_teardrops_to_pads(content: str,
                          best_length_ratio: float = 0.5,
                          max_length: float = 1.0,
                          best_width_ratio: float = 1.0,
                          max_width: float = 2.0,
                          curved_edges: bool = False,
                          filter_ratio: float = 0.9,
                          allow_two_segments: bool = True,
                          prefer_zone_connections: bool = True) -> tuple[str, int]:
    """
    Add teardrop settings to all pads that don't already have them.

    Teardrops are added before the (uuid ...) line in each pad definition.

    Args:
        content: KiCad PCB file content
        best_length_ratio: Target length as ratio of track width (default 0.5)
        max_length: Maximum teardrop length in mm (default 1.0)
        best_width_ratio: Target width as ratio of pad size (default 1.0)
        max_width: Maximum teardrop width in mm (default 2.0)
        curved_edges: Use curved teardrop edges (default False)
        filter_ratio: Min ratio of teardrop to pad size to apply (default 0.9)
        allow_two_segments: Allow teardrops with two segments (default True)
        prefer_zone_connections: Prefer zone connections over teardrops (default True)

    Returns:
        (modified_content, count_of_pads_with_teardrops_added)
    """
    curved_str = "yes" if curved_edges else "no"
    two_seg_str = "yes" if allow_two_segments else "no"
    zone_str = "yes" if prefer_zone_connections else "no"

    teardrop_block = f'''(teardrops
				(best_length_ratio {best_length_ratio})
				(max_length {max_length})
				(best_width_ratio {best_width_ratio})
				(max_width {max_width})
				(curved_edges {curved_str})
				(filter_ratio {filter_ratio})
				(enabled yes)
				(allow_two_segments {two_seg_str})
				(prefer_zone_connections {zone_str})
			)
			'''

    count = 0
    result_parts = []
    last_end = 0
    i = 0

    while True:
        # Find next pad definition
        pad_start = content.find('(pad ', i)
        if pad_start == -1:
            break

        # Find the end of this pad block by counting parens
        depth = 0
        pad_end = pad_start
        for j in range(pad_start, len(content)):
            if content[j] == '(':
                depth += 1
            elif content[j] == ')':
                depth -= 1
                if depth == 0:
                    pad_end = j + 1
                    break

        pad_block = content[pad_start:pad_end]

        # Check if this pad already has teardrops
        if '(teardrops' not in pad_block:
            # Find the (uuid line to insert before it
            uuid_pos = pad_block.find('(uuid ')
            if uuid_pos != -1:
                # Insert teardrop block before uuid
                new_pad_block = pad_block[:uuid_pos] + teardrop_block + pad_block[uuid_pos:]
                result_parts.append(content[last_end:pad_start])
                result_parts.append(new_pad_block)
                last_end = pad_end
                count += 1

        i = pad_end

    # Add remaining content
    result_parts.append(content[last_end:])

    return ''.join(result_parts), count


def add_teardrops_to_vias(content: str,
                          best_length_ratio: float = 0.5,
                          max_length: float = 1.0,
                          best_width_ratio: float = 1.0,
                          max_width: float = 2.0,
                          curved_edges: bool = False,
                          filter_ratio: float = 0.9,
                          allow_two_segments: bool = True,
                          prefer_zone_connections: bool = True) -> tuple[str, int]:
    """Add teardrop settings to every via that does not already have them.

    `--add-teardrops` reached PADS only: `add_teardrops_to_pads` above, with zero
    teardrop references anywhere near via emission, so vias got teardrops on NO
    path (#489 §9). Track-to-via teardrops matter most exactly where this tool is
    weakest -- fine-pitch BGA escape, where a 0.1mm trace meets a 0.25mm via pad --
    and they are the standard mitigation for drill breakout under layer-to-layer
    registration error.

    KiCad accepts the same 9-field `(teardrops ...)` block on a via as on a pad
    (verified by round-tripping SetTeardropsEnabled through pcbnew). The block is
    inserted AFTER `(uuid ...)`, as the via's last child: KiCad's parser does not
    care about child order, and since #748 neither does ours past the geometry
    prefix (`extract_vias` reads net, uuid, free and the protection family by
    token, in any order), but that prefix up to `(layers ...)` is still
    positional, so the block goes last rather than anywhere near it.

    Returns (modified_content, count_of_vias_given_teardrops).
    """
    curved_str = "yes" if curved_edges else "no"
    two_seg_str = "yes" if allow_two_segments else "no"
    zone_str = "yes" if prefer_zone_connections else "no"

    teardrop_block = f'''
		(teardrops
			(best_length_ratio {best_length_ratio})
			(max_length {max_length})
			(best_width_ratio {best_width_ratio})
			(max_width {max_width})
			(curved_edges {curved_str})
			(filter_ratio {filter_ratio})
			(enabled yes)
			(allow_two_segments {two_seg_str})
			(prefer_zone_connections {zone_str})
		)'''

    count = 0
    result_parts = []
    last_end = 0
    i = 0

    while True:
        via_start = content.find('(via', i)
        if via_start == -1:
            break
        # '(via' must be the whole token, not a prefix of something else.
        nxt = content[via_start + 4:via_start + 5]
        if nxt and nxt not in ' \t\r\n(':
            i = via_start + 4
            continue

        depth = 0
        via_end = via_start
        for j in range(via_start, len(content)):
            if content[j] == '(':
                depth += 1
            elif content[j] == ')':
                depth -= 1
                if depth == 0:
                    via_end = j + 1
                    break

        via_block = content[via_start:via_end]

        if '(teardrops' not in via_block:
            uuid_match = re.search(r'\(uuid\s+"[^"]*"\)', via_block)
            if uuid_match:
                cut = uuid_match.end()
                new_via_block = via_block[:cut] + teardrop_block + via_block[cut:]
                result_parts.append(content[last_end:via_start])
                result_parts.append(new_via_block)
                last_end = via_end
                count += 1

        i = via_end

    result_parts.append(content[last_end:])
    return ''.join(result_parts), count


def swap_pad_nets_in_content(content: str, pad1: Pad, pad2: Pad) -> str:
    """
    Swap the net assignments of two pads in the KiCad PCB file content.

    Finds each pad by its component reference and pad number, then swaps their (net ...) declarations.
    """
    def find_pad_net_spans(content: str, component_ref: str, pad_number: str) -> List[Tuple[int, int, str]]:
        """(start, end, match_text) of EVERY matching pad's (net ...) token.

        #369 A8: returns ALL same-number pads, not just the first -- connector
        shields / split EP paddles legally repeat one pad number, and swapping
        only the first left the twins on the old net (half-applied swap =
        short/open at the target).

        #726: the footprint is located by the PARSER's key rather than by its
        Reference string, so the KiCad 6/7 `(fp_text reference ...)` form is
        handled for free and a duplicated reference resolves to the one block
        the pad actually belongs to. Bailing here AFTER the segment/via
        relabels have applied ships mixed-net copper, so a silent miss is the
        expensive failure."""
        from kicad_parser import iter_footprint_blocks
        spans = []

        # Blocks are resolved by the PARSER's key (#726). `component_ref` comes
        # off a `kicad_parser.Pad`, so on a board with two blocks named `TP4`
        # it is `TP4~2` -- a name the old Reference-string match could never
        # find, which made this a SILENT no-op after the segment/via relabels
        # had already applied. Matching the string was equally wrong the other
        # way: it took the first block carrying the name, which is a different
        # physical part than the one the pad belongs to.
        for fp_start, fp_end, fp_text, _raw_ref, key in iter_footprint_blocks(
                content):
            if key != component_ref:
                continue

            # Find every pad with this number in this footprint, quoted or in
            # the older unquoted spelling KiCad still reads (#1290)
            _num = re.escape(pad_number)
            _bare = (f'|{_num}(?=\\s)'
                     if pad_number and re.fullmatch(r'[^\s()"]+', pad_number) else '')
            pad_pattern = rf'\(pad\s+(?:"{_num}"{_bare})\s+\w+\s+\w+'
            for pad_match in re.finditer(pad_pattern, fp_text):
                pad_start_rel = pad_match.start()
                # Find end of this pad block
                depth = 0
                pad_end_rel = pad_start_rel
                for i, char in enumerate(fp_text[pad_start_rel:], pad_start_rel):
                    if char == '(':
                        depth += 1
                    elif char == ')':
                        depth -= 1
                        if depth == 0:
                            pad_end_rel = i + 1
                            break

                pad_text = fp_text[pad_start_rel:pad_end_rel]

                # Find the (net id "name") or (net "name") in this pad
                net_match = re.search(r'\(net\s+\d+\s+"(?:[^"\\]|\\.)*"\)', pad_text)
                if not net_match:
                    # KiCad 10: (net "name") with no numeric ID
                    net_match = re.search(r'\(net\s+"(?:[^"\\]|\\.)*"\)', pad_text)
                if not net_match:
                    # the older spelling's bare name, (net 3 GND) / (net GND)
                    net_match = re.search(r'\(net\s+(?:\d+\s+)?(?!\d+\))[^\s()"]+\)',
                                          pad_text)
                if net_match:
                    # Convert to absolute positions in content
                    abs_start = fp_start + pad_start_rel + net_match.start()
                    abs_end = fp_start + pad_start_rel + net_match.end()
                    spans.append((abs_start, abs_end, net_match.group()))
            if spans:
                return spans  # the right footprint was found; done

        return spans

    # Find both pads' net declarations (all same-number twins included)
    spans1 = find_pad_net_spans(content, pad1.component_ref, pad1.pad_number)
    spans2 = find_pad_net_spans(content, pad2.component_ref, pad2.pad_number)

    if not spans1 or not spans2:
        print(f"  WARNING: Could not find pad(s) to swap nets")
        if not spans1:
            print(f"    Missing: {pad1.component_ref} pad {pad1.pad_number}")
        if not spans2:
            print(f"    Missing: {pad2.component_ref} pad {pad2.pad_number}")
        return content

    net1_text = spans1[0][2]
    net2_text = spans2[0][2]

    # Swap every span, highest file position first so indices stay valid
    repls = ([(s, e, net2_text) for s, e, _ in spans1]
             + [(s, e, net1_text) for s, e, _ in spans2])
    for s, e, txt in sorted(repls, key=lambda r: r[0], reverse=True):
        content = content[:s] + txt + content[e:]

    return content
