# KiCad Writer API (`kicad_writer`, `output_writer`)

Writing copper back to `.kicad_pcb` files. Two layers:

- **`kicad_writer.py`** — the building blocks: add tracks/vias from plain
  dicts, generate S-expressions, swap nets/layers of existing copper, zones,
  teardrops. Use this from your own scripts.
- **`output_writer.py`** — the routing pipeline's orchestrator
  (`write_routed_output`): applies target swaps, layer modifications, and
  polarity fixes in the right order, then inserts all routed copper. Use this
  when you have full routing results.

Both preserve the original file content and append/edit in place — nothing
else in the file is regenerated, so user edits, footprints, and zones
survive untouched. Every new element gets a fresh UUID. The file-level
writers also make small edits of their own on every write: copper text
and net-less copper logos move off copper ([below](#text-and-teardrops)),
and zero-length Edge.Cuts primitives are dropped (`strip_zero_length_edge_cuts`;
KiCad reads each as a malformed outline). `add_tracks_and_vias_to_pcb` and
`write_routed_output` first copy the input's sibling files (`.kicad_pro`,
`.kicad_prl`, `.kicad_dru`, `.design-brief.json`) beside the output, never
over an existing one, so the output does not lose its DRC floor (#441).

Examples run from the repository root with the engine directory on the
import path: `PYTHONPATH=py_router python3 <your script>` (see the
[overview](python-api.md)).

## Contents

- [Adding tracks and vias](#adding-tracks-and-vias)
- [KiCad 9 vs KiCad 10](#kicad-9-vs-kicad-10)
- [S-expression generators](#s-expression-generators)
- [Modifying existing copper](#modifying-existing-copper) (net swaps, layer changes)
- [Text and teardrops](#text-and-teardrops)
- [`output_writer.py`](#output_writerpy)

## Adding tracks and vias

### `add_tracks_and_vias_to_pcb`

```python
add_tracks_and_vias_to_pcb(input_path: str, output_path: str,
                           tracks: List[Dict], vias: List[Dict] = None,
                           remove_vias: List[Dict] = None,
                           net_id_to_name: Dict[int, str] = None,
                           add_teardrops: bool = False) -> bool
```

The main entry point for scripting. Reads `input_path`, appends the given
copper, writes `output_path`. Returns `True` on success.

The net dialect follows the input file ([KiCad 9 vs KiCad 10](#kicad-9-vs-kicad-10)):
`net_id_to_name` is used on a name-net board, and derived from the file when
omitted there (the synthetic IDs match any caller that got its `net_id`s from
parsing that file); on a numeric board it is ignored. `add_teardrops=True`
adds KiCad teardrop settings to every pad and via, this call's new vias
included (the CLIs' `--add-teardrops`).

Track dicts:

```python
{'start': (x, y), 'end': (x, y),   # mm
 'width': 0.25,                    # mm
 'layer': 'F.Cu',
 'net_id': 42}
```

Via dicts:

```python
{'x': 105.0, 'y': 100.0,           # mm
 'size': 0.6, 'drill': 0.3,        # mm
 'layers': ['F.Cu', 'B.Cu'],
 'net_id': 42,
 'free': False}                    # optional; True marks the via free
```

A FREE via keeps the net the file gives it: KiCad's connectivity pass never
re-nets it from the copper it touches. Set it on a via whose only connection
is its pour (stitching and fence vias, GND return vias), as KiCad's own via
tool does for a via placed on a zone with no track or pad under it; without
it `pcbnew.LoadBoard` and kicad-cli give such a via the net of any stored
fill of another net it sits in (#2067). The token follows the board's file
format (`via_free_sexpr`): `(free yes)` from KiCad 8's format on
(`FREE_VIA_BOOL_MIN_VERSION`), a bare `(free)` before it, which is all a KiCad
6/7 reader takes. The writers pass `file_version=` for it.

A via dict that re-emits a via the board already had also carries that via's
`'tenting_attrs'`, `'inherit_when_unspecified': True` and `'via_type'` (see
[Via protection](#via-protection-tenting_attrs) and [Via type](#via-type-via_type));
a new via carries none of them.

`remove_vias` takes dicts with `x`/`y` keys (and optionally `net_id`, which
keeps a different net's via at that spot); one matching via per dict is
deleted from the file before the new copper is added. The match is by
position, with any numeric spelling of the coordinate accepted, so take the
coordinates from a parse of the same file.

There is also `add_tracks_to_pcb(input_path, output_path, tracks,
net_id_to_name=None)` for segments only.

### Example: drawing a box of tracks

```python
from kicad_parser import parse_kicad_pcb, pcb_uses_name_nets
from kicad_writer import add_tracks_and_vias_to_pcb

board = 'kicad_files/kit-dev-coldfire-xilinx_5213.kicad_pcb'
pcb = parse_kicad_pcb(board)
gnd = next(n for n in pcb.nets.values() if n.name == 'GND')

corners = [(100, 100), (110, 100), (110, 110), (100, 110), (100, 100)]
tracks = [{'start': corners[i], 'end': corners[i + 1],
           'width': 0.3, 'layer': 'F.Cu', 'net_id': gnd.net_id}
          for i in range(4)]
vias = [{'x': 100, 'y': 100, 'size': 0.6, 'drill': 0.3,
         'layers': ['F.Cu', 'B.Cu'], 'net_id': gnd.net_id}]

names = pcb.net_id_to_name if pcb_uses_name_nets(pcb) else None
ok = add_tracks_and_vias_to_pcb(board, 'box_output.kicad_pcb',
                                tracks, vias, net_id_to_name=names)
print('wrote box_output.kicad_pcb' if ok else 'failed')
```

## KiCad 9 vs KiCad 10

KiCad 10 files reference nets by **name**, KiCad 9 by **numeric ID**. The
file-level writers (`add_tracks_to_pcb`, `add_tracks_and_vias_to_pcb`,
`write_routed_output`) read the dialect from the INPUT file's content
(`kicad_parser.board_uses_name_nets`, which looks at the net tokens, not the
version stamp), so the output keeps the dialect it came in with:

| Input file uses | `net_id_to_name` you pass | Output |
|-----------------|---------------------------|--------|
| a numeric `(net 42 "GND")` table | ignored | `(net 42)` |
| name refs `(net "GND")` | used; derived from the file when `None` | `(net "GND")` |

A file that mixes the two is what this guards against: KiCad 9 reads name
refs in a numeric board as net-less.

The S-expression generators and content helpers below have no file to look
at: they write name refs when given a `net_name` (`use_net_name=True` for
zones and rule areas) and numeric IDs otherwise. Choose from the parsed
board's dialect, the pattern the CLIs use:

```python
from kicad_parser import pcb_uses_name_nets
names = pcb.net_id_to_name if pcb_uses_name_nets(pcb) else None
```

Feeding a generator the wrong dialect — name refs into a numeric file, or
numeric IDs into a name-net one — produces copper KiCad won't connect to the
right nets; this is the most common scripting mistake.

## S-expression generators

Lower-level functions that return formatted S-expression strings (with fresh
UUIDs, coordinates to 6 decimals). Use them if you're assembling file content
yourself:

```python
generate_segment_sexpr(start, end, width, layer, net_id, net_name=None,
                       mask_exposed=False, mask_margin=None) -> str
generate_via_sexpr(x, y, size, drill, layers, net_id,
                   free=False, net_name=None, tenting_attrs=None,
                   inherit_when_unspecified=False, via_type=None,
                   file_version=None) -> str
generate_gr_line_sexpr(start, end, width, layer) -> str      # debug graphics
generate_gr_text_sexpr(text, x, y, layer, size=0.5, angle=0) -> str
generate_zone_sexpr(net_id, net_name, layer, polygon_points,
                    clearance=0.2, min_thickness=0.1,
                    thermal_gap=0.2, thermal_bridge_width=0.2,
                    direct_connect=True, use_net_name=False,
                    priority=0, holes=(), name='') -> str   # holes: cut-out outlines
generate_rule_area_sexpr(layers, polygon_points, name,
                         not_allowed=('tracks', 'vias', 'copperpour'),
                         use_net_name=False) -> str
generate_keepout_zone_sexpr(layers, polygon_points, name,
                            use_net_name=False) -> str  # blocks copper pour only
zone_overlap_priorities(zones) -> List[int]   # zones: [(layer, net_id, polygon)]
```

If `net_name` is given (or `use_net_name=True` for zones and rule areas),
KiCad 10 format is emitted; otherwise KiCad 9. `generate_zone_sexpr` is what
`route_planes.py` uses to create power/ground planes; `direct_connect=True`
makes solid pad connections instead of thermal reliefs. Overlapping zones on
one layer need distinct `priority` values: of different nets, or KiCad breaks
the tie on their (freshly minted) UUIDs and the fill changes from run to run;
of one net too, or KiCad's DRC reports them as intersecting zones (an error),
though their copper merges either way. `zone_overlap_priorities` assigns them,
the smaller zone winning, and leaves a zone that overlaps nothing at 0.

`generate_rule_area_sexpr` writes a KiCad keep-out rule area forbidding each
of `RULE_AREA_FLAGS` (`tracks`, `vias`, `pads`, `copperpour`, `footprints`)
named in `not_allowed` (an unknown flag raises `ValueError`); the parser reads
it back into `board_info.keepouts`.

```python
from kicad_writer import generate_segment_sexpr
print(generate_segment_sexpr((100.0, 100.0), (105.0, 100.0),
                             0.25, 'F.Cu', 42))
```

### Via type (`via_type`)

`generate_via_sexpr(..., via_type=...)` takes the via's own `Via.via_type`.
`'blind'`, `'buried'` or `'micro'` writes KiCad's type word (`(via micro ...`);
anything else writes none. KiCad loads a via with no type word as a THROUGH via
whatever its `(layers ...)` says, so every site that puts an EXISTING via back
-- a restore, a re-placed or kept via, route.py's #666 re-emit, the placement
via-nudge -- passes the type it read, and a via the tool adds passes `None`
(it is a through via). Via dicts that copy an existing via's `layers` carry a
`'via_type'` key for the same reason. The word is written as read, so KiCad
10's `buried` (which KiCad 9 refuses to load) only goes back into the KiCad 10
file it came from. On the plugin side `gui_utils.set_via_layers` does the same
for a `PCB_VIA`, setting the type BEFORE the layer pair: pcbnew snaps a through
via's pair to F.Cu/B.Cu as it is set. `tests/test_749_via_protection_emit_sites.py`
holds every emit and copy site to this.

### Via protection (`tenting_attrs`)

`tenting_attrs` is a via's own protection spec -- `Via.tenting_attrs`, the
`(tenting ...)` / `(covering ...)` / `(plugging ...)` / `(capping ...)` /
`(filling ...)` family, see `docs/api-kicad-parser.md`. What is emitted
depends on it alone (#489 s8, #741):

| `tenting_attrs` | Emitted |
|---|---|
| a non-empty parsed spec | that spec, in canonical token order |
| `None` or `{}` | **nothing** -- the via inherits the board's `(setup ...)`, in either net dialect |

`inherit_when_unspecified` no longer changes the output: emitting nothing for an
empty spec is now the behaviour in every case. It is kept because callers pass
it and because it still records, at the call site, that a via ALREADY EXISTED.
The old KiCad-10 fallback to front+back tenting is gone -- see below.

### Why an unspecified via emits nothing

Probed against pcbnew 10.0.0: a via left at `TENTING_MODE_FROM_BOARD`
serialises with **no token**, and a token appears **only** when the via
explicitly overrides the board -- KiCad writes one even when the overriding
value equals the board default. So a token is a statement that this via is
special. Stamping one on a via the tool added converts an inheriting via into
an override, which is not a decision this tool was ever asked to make.

Two rules were retired to get here:

* **The hardcoded front+back tenting** on KiCad-10 output. Measured over 886
  corpus boards, three (`nanovoltmeter_marge`, `hexberry_fpga`, `pedal_404`)
  declare `(tenting (front no) (back no))` board-wide, and every via the tool
  added to them came back tented -- tenting a via the designer said to leave
  exposed, which is a fab error rather than a cosmetic one. It hid because
  KiCad's FACTORY policy is tented front+back, so on an ordinary board the
  stamp and the inheritance agree.
* **The board's prevailing via spec as the added-via default** (the #489 s8
  rule).
  Across those same 886 boards a prevailing spec never once disagreed with the
  board's own `(setup ...)`, so it only ever wrote a redundant token -- and the
  tool then read its OWN stamps back as "the board's convention" on the next
  run. orangecrab_ext_pll's 136 `(tenting …)` tokens are byte-identical to
  `generate_via_sexpr` output; hackrf_one's pristine source has **0/498** vias
  declaring anything, its 498 tokens being KiCad 10's upgrade migration writing
  out the factory defaults.

**Pass the spec back for any via that already existed.** A via you re-place
without it -- rip-up, sub-grid nudge, tap relocation -- loses its spec and
ships inheriting the board's setup, which is wrong for a via-in-pad that had
IPC-4761 Type VII (filled + capped + plated).

**Pass `inherit_when_unspecified=True` for any via that already existed.** An
empty spec emits nothing in every case now, so the flag no longer changes the
output (it once stopped the retired front+back default); it records at the
call site that the via existed. This matches the GUI side --
`gui_utils.apply_via_protection` returns early on an empty spec, because
pcbnew's `*_MODE_FROM_BOARD` already means inherit.

**And keep the board's net dialect**, with `via_net_name(net_id,
net_id_to_name)` -- the ONE resolver, used by every emit site (#749 D).
`net_id_to_name` has no key `0` on a name-net board (`extract_nets` records
`name_to_id[""] = 0` but never builds a `Net` for id 0), so a plain `.get`
sends every no-net via down the numeric dialect. On a name-net board that is
the mixed-dialect state `tests/stress/fix_mixed_net_refs.py` exists to undo.

It used to be worse than a dialect slip: `generate_via_sexpr` picks the dialect
from `net_name` and the protection tokens from `tenting_attrs` independently,
and `extract_vias`' numeric pattern had no gap for those tokens -- so a numeric
ref emitted alongside a spec produced a via the parser could not read back at
all, and the barrel VANISHED from the model. That is #748, fixed in the parser:
both dialects now tolerate the protection family in any position. The resolver
still matters, because emitting the board's own dialect is right regardless.

### Which sites pass what

| Site | Vias it emits | What it passes |
|---|---|---|
| `output_writer` | routed + swap vias | the via's own spec, else nothing |
| `add_tracks_and_vias_to_pcb` | depends on caller | the via dict's `tenting_attrs` / `inherit_when_unspecified`, else nothing (#749 A) |
| `route.py` #666 re-emit | PRE-EXISTING copper the write lost | own spec + `inherit_when_unspecified=True` |
| `bga_fanout`, `qfn_fanout`, `route_planes` | new | nothing -> inherits `(setup ...)`, EXCEPT a via in a pad or paste opening: Type VII (see below) |
| `kicad_oracle` (3 weld/link sites) | new | nothing, spelled out as `None` (#749 B) |
| `plane_io.write_plane_output` (`create_plane`) / `repair_planes` | new | the via's own spec, else nothing |
| `py_placer/placement/writer.py` | re-placed (the #313 nudge) | own spec + `inherit_when_unspecified=True` (#741) |
| `py_tools/check_join.py` | staged join vias | the via's own spec: Type VII when under solder (#962), else nothing |

`tests/test_749_via_protection_emit_sites.py` walks the AST of the modules
that call `generate_via_sexpr` (`kicad_oracle`, `plane_io`, `repair_planes`,
`output_writer`, `kicad_writer`, `check_join`) and fails on a call with no
`tenting_attrs=`, and of every module under `py_router`, `py_placer`,
`py_tools` and `kicad_routing_plugin` for a call with no `via_type=`, so a NEW
emit site that forgets is caught rather than discovered on a board.

**GUI side**, `kicad_parser.pcbnew_via_protection_attrs(via, text_specs)` is the
reader, not `_pcbnew_via_protection_attrs`: the shipping KiCad 10.0.0 SWIG
wrapper does not export the `TENTING_MODE_*` family, so the live-object reader
answers `{}` for every via and the resolver falls back to the board file (#751).
A KiCad 9 via has a tenting and nothing else; it is given in the words of that
KiCad's file, the tented sides (`front`, `front back`) or `none`, and
`apply_via_protection` reads those words too.

**CLI and GUI now agree on new vias.** The GUI builds a `PCB_VIA` and calls
`apply_via_protection`, which returns early on an empty spec and leaves every
mode at `*_MODE_FROM_BOARD` -- inheriting the board's `(setup ...)`. The CLI
emits no token, which is the same thing in the file. There is no longer a
CLI-only default to drift.

For vias you **add**, pass nothing: no token means the via inherits the board's
`(setup ...)`, which is what KiCad does for a via a user places.

### The one exception: a via the tool adds in a pad or paste opening (#962)

Solder paste printed onto a via barrel wicks into it unless the via is
IPC-4761 Type VII, filled AND capped. So a via UNDER SOLDER -- its barrel
overlaps a same-net SMD pad or a paste opening of its own net -- is stamped
`fab_notes.TYPE_VII_STAMP = {'capping': 'yes', 'filling': 'yes'}` when THIS
run created the site: it added the via, or a part it moved put a pad or paste
opening onto an input via (`site_created`; `place_fanout_clearance` pulls cap
pads onto same-net vias by design). Tenting, covering and plugging are not
stamped; they keep inheriting. The decision is
`fab_notes.via_protection_stamps(vias, input_snapshot, pcb_data)`, and a via
is left alone when:

- the input board already had a via at that spot, already under solder
  (`via_snapshot`, taken before the run changes the board; pass it the
  board as well when the run MOVES PARTS, so it records who was under
  solder). If that input via carried a spec and the shipped one does not, it
  was stripped and laid again, and the input's spec is handed back
  (`restored`);
- its spec DECIDES capping or filling (the designer's decision). A spec that
  only tents or covers says nothing about either, so Type VII is merged into
  it; the file stamper inserts only the tokens a via block lacks;
- the board's setup already makes it filled and capped;
- the FILE FORMAT predates per-via capping/filling. KiCad 10 added them;
  KiCad 9.0's parser has no case for either token (read from its source, not
  probed), so a 20241229 board gets NO token; the via is counted
  `unstampable` and the requirement goes on the fab drawing.

It runs at SHIP time, after the passes that add vias: `route.py` after the
late orphan sweep, `create_plane` after `_finalize_plane_copper`,
`route_planes --add-gnd-vias` and the planes tab's GND return vias,
`repair_planes` after the oracle, `route_diff` after its writes, the BGA and
QFN fanouts over every via they return, `place_fanout_clearance` after its
moves and the fanout tab's cap optimisation, the GUI oracle fallback, and
`check_join`. (The `route_planes` CLI's `clean_plane_copper` runs after its
stamp and can REMOVE vias, so that record can over-count; it adds none.) The
CLI stamps the written file by uuid
(`kicad_writer.stamp_via_protection_in_content`); the GUI sets `tenting_attrs`
on its in-memory vias, which `apply_via_protection` writes. The record is
published as `via_in_pad` ({count, sites, stamped, restored, protected,
unstampable, site_created, unprotected, note}, plus `written` when a file
stamp could not place every token) on the route step's merged `--json-out`
summary and on `results_data`. The early `JSON_SUMMARY` lines predate the
finalize, so route.py prints the record on its own `VIA_IN_PAD_JSON:` line
(as route_diff and repair_planes do), and
`route_summary.merge_route_summaries` folds the last one in: the file and the
merged stdout stay one document. `check_drc` reports what still ships unprotected as
`via-in-paste` (on a pre-KiCad-10 file it accepts them as
`undeclarable-via-in-paste` and counts them, since that file cannot declare
Type VII at all).

## Modifying existing copper

These operate on file **content strings** (read the file yourself, call,
write back). They're the machinery behind target swaps, polarity fixes, and
stub layer switching.

### `modify_segment_layers`

```python
modify_segment_layers(content: str, segment_mods: List[Dict],
                      unapplied_out: List[Dict] = None)
    -> Tuple[str, int]   # (new_content, modified_count)
```

Each mod: `{'start': (x, y), 'end': (x, y), 'net_id': int,
'old_layer': str, 'new_layer': str}`, plus `'net_name'` for a name-net file.
Matches segments by endpoints (either order) and net, then rewrites the
layer; chained mods on one segment land on the last layer. Falls back to
coordinate+old_layer matching when net IDs have already been swapped. Pass a
list as `unapplied_out` to collect the mods that matched no segment in the
file: the in-memory board has already moved that copper, so a silent miss
ships a file that disagrees with it.

### `swap_segment_nets_at_positions`

```python
swap_segment_nets_at_positions(content, positions: set,
                               old_net_id: int, new_net_id: int,
                               layer: str = None,
                               old_net_name=None, new_net_name=None)
    -> Tuple[str, int]
```

Reassigns every segment whose start **or** end is in `positions` (build the
set with `routing_utils.pos_key`) from one net to another. Always pass
`layer` when you can — without it, stubs on other layers sharing the same
XY get swapped too. Pass the `*_net_name` arguments for KiCad 10 files.

### `swap_via_nets_at_positions`

```python
swap_via_nets_at_positions(content, positions: set,
                           old_net_id: int, new_net_id: int,
                           tolerance: float = 0.02,
                           old_net_name=None, new_net_name=None)
    -> Tuple[str, int]
```

Same idea for vias, with a distance tolerance (mm) since via centers can be
slightly off segment endpoints.

### `swap_pad_nets_in_content`

```python
swap_pad_nets_in_content(content: str, pad1: Pad, pad2: Pad) -> str
```

Swaps the `(net ...)` declarations of two pads (located by
`component_ref` + `pad_number`). Used for diff-pair polarity fixes. The
in-memory counterpart is
[`pcb_modification.swap_pad_nets_in_pcb_data`](api-pcb-modification.md#swap_pad_nets_in_pcb_data) —
apply both if you keep routing afterwards.

### Changing a track's width

```python
set_track_widths(content, widths) -> Tuple[str, set]   # {uuid: mm}
```

Gives the `(segment ...)` and `(arc ...)` blocks named by uuid that width where
they stand and leaves the rest of each as it is: its uuid, and with it its
group, its arc, lock and solder-mask opening. Returns the uuids changed; one
that is on no block, or on more than one, is not among them. Prefer it to
removing a track and laying it again wider.

### Removing copper

```python
remove_segments_from_content(content, segments, net_id_to_name=None,
                             unmatched_out=None,
                             match_width=False) -> Tuple[str, int]
remove_vias_from_content(content, vias, net_id_to_name=None,
                         unmatched_out=None) -> Tuple[str, int]
assert_balanced_sexpr(text, label='board')   # raises ValueError
```

Delete whole `(segment ...)` / `(via ...)` blocks matching the given
`Segment` / `Via` objects: a segment by its unordered endpoint pair, layer and
net, a via by position and net. An `(arc ...)` track goes when every chord the
parser made of it (`Segment.arc`) is among them, and stays when one is missing
(`whole_arcs`, which the plugin's strip of the live board asks too). Each net token is read in whichever dialect
its own block uses, so a mixed-dialect file still matches. Removal is a
counted multiset: of N identical blocks, only as many as you list go.
`unmatched_out` collects the objects that matched nothing. Where several
segments of different widths lie on one span, the block of the target's own
width is taken first; `match_width=True` takes only that one.
`assert_balanced_sexpr` is the backstop before a write (#523): a text
transform that ate or duplicated a paren would ship a file KiCad cannot load
while this repo's own text checkers grade it normally.

## Text and teardrops

```python
move_copper_text_to_silkscreen(content: str) -> str
```

Moves board text (`gr_text` and `gr_text_box`) and the text of parts
(`fp_text`, and a field drawn on the board, not a hidden one) off every copper
layer so it doesn't collide with routed copper (text is not modelled as copper):
`F.Cu`/`B.Cu` to the matching silkscreen layer, an inner copper layer to
`Cmts.User` (#2104). Knockout text keeps its `knockout` token on the new layer.
The mapping is `kicad_parser.copper_text_destination(layer)`, which the GUI's
mover (`gui_utils.move_copper_text_off_copper_board`, run on apply when *Move
copper text to silkscreen* is checked) asks too. `write_routed_output` and
`add_tracks_*` call this automatically. A companion
`move_copper_graphics_to_silkscreen(content)` does the same for net-less copper
logos/artwork (graphic polys, lines, arcs). The GUI plugin mirrors both moves on
apply (via `kicad_routing_plugin/gui_utils.move_copper_graphics_to_silkscreen_board`)
so its output matches the CLI writer (issue #146).

**Board-level `gr_*` only, since #908.** A footprint shape cannot carry a
`(net …)` in KiCad, so the "net-tied copper is functional, leave it" guard was
a no-op for `fp_*` and every footprint copper shape was relocated on every
write — including a part's own land-pattern copper. Both fronts now ask
`kicad_parser.footprint_copper_is_functional(pad_count)`: a footprint **with**
copper pads keeps its copper (the parser models it, so nothing routes over it
any more), a **pad-less** one is a logo and is relocated exactly as before --
from the two outer layers; on an inner one its copper stays, and the parser
models it.
The pass reports what it kept as well as what it moved.

```python
add_teardrops_to_pads(content: str, best_length_ratio=0.5, max_length=1.0,
                      best_width_ratio=1.0, max_width=2.0,
                      curved_edges=False, filter_ratio=0.9,
                      allow_two_segments=True,
                      prefer_zone_connections=True) -> Tuple[str, int]
```

Adds a `(teardrops ...)` settings block to every pad that lacks one; returns
the modified content and the count. Exposed on the CLIs as `--add-teardrops`.

```python
add_teardrops_to_vias(content: str, ...same parameters...) -> Tuple[str, int]
```

The same for **vias**, which got teardrops on no path at all before #489 §9 —
track-to-via teardrops matter most exactly where a 0.1 mm trace meets a 0.25 mm
via pad in a fine-pitch escape. Two details:

- The block is inserted **after** the via's `(uuid ...)`, as its last child.
  KiCad does not care about child order (verified by round-trip through pcbnew:
  0 vias reported `GetTeardropsEnabled()` before, all 63 after), and this
  repo's parser reads every via field after `(layers ...)` by its own token
  (#748), so the position costs nothing either way. A uuid-less via has no
  anchor and is skipped by this pass (benign: the tool's own output always
  writes uuids).
- Both writers run this pass **last**, after the run's new copper is inserted,
  so vias *this run placed* get teardrops too. Running it on the input text
  covered only pre-existing vias (63 of 81 on megadesk).

Idempotent: a via that already has a block is skipped.

## `output_writer.py`

### `write_routed_output`

```python
write_routed_output(input_file: str, output_file: str,
                    results: List[Dict],
                    all_segment_modifications: List,
                    all_swap_vias: List,
                    target_swap_info: List[Dict],
                    single_ended_target_swap_info: List[Dict],
                    pad_swaps: List[Dict],
                    pcb_data,
                    debug_lines: bool = False,
                    exclusion_zone_lines: List = None,
                    boundary_debug_labels: List = None,
                    skip_routing: bool = False,
                    add_teardrops: bool = False,
                    all_swap_segments: List = None,
                    segments_to_remove: List = None,
                    vias_to_remove: List = None) -> bool
```

The single exit point of `route.py`/`route_diff.py`. Each entry in `results`
is one routed net's result dict; the keys that matter here are
`new_segments` (list of `Segment`-like objects) and `new_vias` (list of
`Via`-like objects). The remaining arguments carry layer modifications and
swap records accumulated during routing; pass empty lists when you have
none. `segments_to_remove` / `vias_to_remove` are input-file copper to strip
(dead ends the final sweep flagged, #84; the old vias of a ripped and
rerouted net, #103), and `all_swap_segments` the stub segments a bare-pad
target swap added. Returns `False` without writing when there is nothing to
write.

Steps, in order (the order matters — layer modifications are recorded with
post-swap net IDs, so swaps must hit the file first):

1. Seed the output's sibling files; move copper text and logos off
   copper; drop zero-length Edge.Cuts
2. Add pad teardrops (optional)
3. Strip `segments_to_remove` / `vias_to_remove`
4. Apply diff-pair target swaps (segments, vias, pads)
5. Apply single-ended target swaps
6. Apply stub layer modifications (a mod that matched nothing is named in a
   warning)
7. Apply polarity pad/stub swaps
8. Strip again whatever step 3 missed because a swap or layer change had
   not reached the file yet
9. Insert all new segments and vias (plus debug geometry on User layers
   when `debug_lines=True`)
10. Add via teardrops (optional), so this run's vias get them too

Minimal scripted use, with routed results in hand:

```python
from output_writer import write_routed_output

write_routed_output(
    'input.kicad_pcb', 'routed.kicad_pcb',
    results=results,                  # from the routing loops
    all_segment_modifications=[], all_swap_vias=[],
    target_swap_info=[], single_ended_target_swap_info=[],
    pad_swaps=[], pcb_data=pcb)
```

If you only need to add copper and have no swaps, prefer
[`add_tracks_and_vias_to_pcb`](#add_tracks_and_vias_to_pcb) — it takes plain
dicts.

Debug geometry layers (with `debug_lines=True`): raw A* path on `User.9`,
simplified path on `User.8`, connector segments on `User.3`, stub arrows on
`User.4`, BGA exclusion-zone rectangles plus stub/pad proximity circles on
`User.5`, boundary labels on `User.6`.

## Gotchas

- **Generators and content helpers take the dialect you give them**: pass
  net names only for a name-net file (`pcb_uses_name_nets`, see
  [above](#kicad-9-vs-kicad-10)). The file-level writers decide for
  themselves.
- **Position-based matching is exact-ish**: net/via swap helpers round
  through `pos_key` / tolerances, but coordinates must come from the same
  parse of the same file. Re-parse after each content rewrite if you chain
  operations that depend on positions.
- **These functions edit file text with regex/paren matching.** Hand-mangled
  or exotic files may not match; the functions then skip silently (counts in
  the return values tell you how many elements were actually touched —
  check them).
- **Writers don't validate clearances.** Run `check_drc.py` (see
  [Utilities](utilities.md)) on anything you generate.
