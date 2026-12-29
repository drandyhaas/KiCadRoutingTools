# Net Analysis API (`net_queries`, `connectivity`)

- **`net_queries.py`** — questions about *nets*: which match a pattern,
  which are differential pairs, which are power nets, what order to route
  them in (MPS), how long a route is.
- **`connectivity.py`** — questions about *copper*: which segments are
  connected, where stubs end, which pads still need connecting.

Examples run from the repository root with the engine directory on the
import path: `PYTHONPATH=py_router python3 <your script>` (see the
[overview](python-api.md)).

## `net_queries.py`

### Pattern matching

#### `matches_net_filter`

```python
matches_net_filter(net_name: str, patterns: List[str], net_names=None) -> bool
```

fnmatch-style wildcards (`*`, `?`), with `!` prefix for exclusion. A name
matches if it matches at least one inclusion pattern (when any exist) and no
exclusion pattern. Exclusion-only lists match everything not excluded.

Matching is case-sensitive and sheet-path aware (`net_pattern_matches`,
#493): a pattern with no `/` (`GND`, `VCC*`) also matches the last path
component of a hierarchical net, so `GND` matches `/GND` and `/Analog/GND`;
a pattern with a `/` is matched against the full name only. A `!`-pattern
that names a net verbatim is that active-low net, not an exclusion (`!RESET`),
and `\!FOO` is always the literal name `!FOO` (#177). A pattern equal to a
net's name (or, with no `/`, to its last component) always matches it, so a
bus member `D[3]` selects itself, where fnmatch alone reads `[3]` as a class
(#1641). `net_pattern_matches(name, pattern, known_net_names)` also makes
such a pattern -- no `*` or `?`, spelling a net in `known_net_names` --
select that net only (not `D3`); `literal_net_patterns(patterns,
board_net_names(pcb))` rewrites a filter that way for any fnmatch matcher
(the fanouts do), and `expand_net_patterns` applies the same rule. With the
board's names, a literal with no `/` that is itself a net's WHOLE name names
that net alone (`named_net`): `ENABLE` is the net `ENABLE`, never also a
sheet's `TEST/ENABLE`, and `GND` is not also a sheet-local `/Expansion/GND`
that is a separate net; a name no net carries whole keeps the sheet-path
reach. `matches_net_filter(name, patterns, net_names)` takes the board's
names the same way, and every caller holding the board passes them.

#### `expand_net_patterns`

```python
expand_net_patterns(pcb_data, patterns: List[str],
                    exclude_unconnected: bool = True,
                    quiet: bool = False) -> List[str]
```

Expands patterns to the actual net names on the board, with the same
matching rules as `matches_net_filter`, dropping `unconnected-*` nets from
wildcards by default (naming one literally still selects it). Patterns apply
in order: each wildcard adds its matches sorted, an exclusion removes what
it matches (and keeps it out of later patterns), and an exclusion-only list
implies a leading `*`. A literal naming no net is kept as given, with a
warning. It prints how many nets each wildcard matched; `quiet=True` prints
only what is wrong with a pattern (it matched nothing, or an unqualified
exclusion also took a namesake), for a caller that resolves many patterns and
reports the totals itself.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import expand_net_patterns

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
print(expand_net_patterns(pcb, ['*lvds_rx1*']))
print(expand_net_patterns(pcb, ['*lvds*', '!*_N']))   # only the P sides
```

#### `nets_for_components`

```python
nets_for_components(pcb_data, patterns, *, mode='any', match='glob',
                    exclude_patterns=None) -> ComponentNetSelection
```

The nets touching a set of footprints — the engine behind `route.py --component`
and the GUI's Comp Filter, shared so a reference cannot select different nets on
the two fronts.

`match` decides what a **bare** token means; a token carrying `*`, `?` or `[` is
an fnmatch glob under both. Matching is case-insensitive.

| `match` | bare token | `'U1'` matches `U10`? | used by |
|---|---|---|---|
| `'glob'` | exact reference | no | CLI, plan replay |
| `'substring'` | substring | yes | GUI Comp Filter (narrow-as-you-type) |

`mode` decides which nets of the matched footprints are selected:

| `mode` | selects |
|---|---|
| `'any'` | net has ≥1 pad on a matched footprint (default) |
| `'between'` | net reaches ≥2 **distinct** matched footprints — the wires between the selected parts |
| `'internal'` | **every** pad of the net is on a matched footprint — nets that never leave the block |

`'internal'` is near-empty for a single selected footprint; that is the correct
answer, not a bug. `exclude_patterns` (e.g. `POWER_NET_EXCLUSION_PATTERNS`) drops
matching nets and reports them in `excluded_names`, so a caller can say what it
dropped instead of dropping it silently.

Returns a `ComponentNetSelection` with `net_names`, `net_ids`, `matched_refs`,
`unmatched_patterns` and `excluded_names`. `unmatched_patterns` exists so a
typo'd reference is reportable: selecting by component and getting nothing back
is otherwise indistinguishable from "this part has no routable nets".

```python
from kicad_parser import parse_kicad_pcb
from net_queries import nets_for_components

pcb = parse_kicad_pcb('kicad_files/splitflap_driver.kicad_pcb')

sel = nets_for_components(pcb, ['U1'])
print(len(sel.net_names), sel.matched_refs)          # U1 only -- not U10

sel = nets_for_components(pcb, ['U*'])               # glob: the whole U series
print(len(sel.matched_refs), 'footprints')

sel = nets_for_components(pcb, ['U1'], match='substring')
print(sel.matched_refs)                              # ['U1', 'U10'] -- GUI behaviour

sel = nets_for_components(pcb, ['U1', 'ZZ99'])
print(sel.unmatched_patterns)                        # ['ZZ99'] -- a typo, reportable
```

### `identify_power_nets`

```python
identify_power_nets(pcb_data, patterns: List[str],
                    widths: List[float]) -> Dict[int, float]
```

Pattern-based power net detection (the engine behind `--power-nets`).
`patterns[i]` gets `widths[i]` (unequal lengths raise `ValueError`); each
pattern is a case-sensitive fnmatch against the full net name, and the first
matching pattern wins, so order patterns most-specific first. Returns
net_id → track width, ready to assign to `GridRouteConfig.power_net_widths`.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import identify_power_nets

pcb = parse_kicad_pcb('kicad_files/kit-dev-coldfire-xilinx_5213.kicad_pcb')
widths = identify_power_nets(pcb, ['*GND*', '*VCC*', '+*V*'], [0.5, 0.4, 0.4])
for net_id, w in sorted(widths.items()):
    print(f"net {net_id:3d} {pcb.nets[net_id].name:12s} -> {w}mm")
```

For datasheet-driven analysis (when net names aren't trustworthy), use the
`/analyze-power-nets` skill instead — see [Power Nets](power-nets.md).

### `find_differential_pairs`

```python
find_differential_pairs(pcb_data, patterns: List[str])
    -> Dict[str, DiffPairNet]
```

The differential pairs of the board that match the patterns, keyed by base
name (when two conventions share a base, the second pair is keyed
`<base>(<style>)`). Which nets are pairs says `board_pairs.board_pairs(pcb_data)`,
the one answer every step asks: `.pairs` and `.none`, each a tuple of `(p, n, base,
why)`, the second the nets named as a pair that are none
([what tells them](differential-pairs.md#identifying-differential-pairs)). One of
those is selected only by a pattern that is the name of one of its nets.
Recognized suffix conventions:

| Style | Example pair |
|-------|--------------|
| `_P` / `_N` | `LVDS0_P`, `LVDS0_N` |
| `_PX` / `_NX` (indexed, index kept in base) | `FE_CLK_P0`, `FE_CLK_N0` |
| `P` / `N` (no underscore) | `CLKP`, `CLKN` |
| `+` / `-` (not a `Net-(<ref>-±)` passive terminal) | `USB+`, `USB-` |
| `_t` / `_c` (DDR true/complement, case-insensitive) | `DQS0_t`, `DQS0_c`, `CK_T`, `CK_C` |
| `_t_X` / `_c_X` (with channel suffix) | `DQS0_t_A`, `DQS0_c_A` |
| `_tX` / `_cX` (no-separator channel) | `DQS0_TA`, `DQS0_CA` |
| `DP` / `DM` / `DN`, `DPLUS` / `DMINUS` (USB) | `USB_DP`, `USB_DM`, `USB_DN` |

For the indexed `_PX` / `_NX` style the trailing index stays in the base name,
so `FE_CLK_P0` pairs only with `FE_CLK_N0` (never `FE_CLK_N1`). For the USB
`DP`/`DM`/`DN` style, `P` is positive and both `M` and `N` are the negative
half, so `/USB_DP` pairs with either `/USB_DM` or `/USB_DN`.

KiCad's `Net-(<ref>-<pin>)` auto-names are unwrapped first, so a buried suffix
like `Net-(U12-USB_D+)` / `Net-(U12-USB_D-)` still pairs. When the unwrapped
pin path is hierarchical (`Net-(U12-GPIO19/.../USB_D-)`, KiCad escapes `/` as
`{slash}`), only the **leaf** segment is used, so the two halves pair even when
their chip-internal prefixes differ (`GPIO19` vs `GPIO20`). User-named
hierarchical nets (not `Net-(...)` auto-names) keep their full path, so
`/bank1/CLK_N` never pairs with `/bank2/CLK_P`.

A bare `+`/`-` suffix on a `Net-(<ref>-+)` / `Net-(<ref>--)` auto-name is **not**
treated as a differential pair: that is a 2-terminal passive's polarity pad
(buzzer, LED, etc.), not a coupled signal. A genuine pair is `FOO+`/`FOO-`,
never `FOO-+`/`FOO--`.

Nets only pair **within the same suffix style**: `CLK+` will never pair with
an unrelated `CLK_N`. Only complete pairs (both sides found) are returned;
each value is a [`DiffPairNet`](api-routing-config.md#diffpairnet).

A pair is selected when **either** half matches the patterns, and the pattern
is matched against the full net name, its leaf (last `/`-separated segment),
the pair base name, and the base name's leaf. So a one-sided glob like `*_P`,
or an explicit base name like `/DVI_CK`, selects the **whole** pair — even for
hierarchical (slash-separated) net names such as `/FPGA-DDR3L/CK0_P`.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import find_differential_pairs

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
pairs = find_differential_pairs(pcb, ['*lvds*'])
for base, pair in sorted(pairs.items())[:5]:
    print(f"{base}: P={pair.p_net_name} (id {pair.p_net_id}), "
          f"N={pair.n_net_name} (id {pair.n_net_id})")
```

The single-net helper is `extract_diff_pair_base(net_name)`, returning
`(base_name, is_positive, style)` or `None`.

`near_miss_diff_pairs(pcb_data)` gives the pairs of a board that these conventions miss
though two pins of one part say that they are pairs: `[{'p', 'n', 'at': (part, pin of p,
pin of n), 'rename': {old: new}}]`, the renames being the ones by which the names alone would tell
([how it decides](differential-pairs.md#pairs-by-names-and-pins)); `board_pairs` takes them in.
`near_miss_text(miss)` puts one into words. `kicad_only_pairs(pcb_data)` gives the
`[(P net, N net)]` that KiCad's own router pairs by their names and `route_diff.py` does not.

A project can also declare its pairs by a net class. `board_class_pairs(pcb_path,
net_names)` gives those: `[{'p', 'n', 'class', 'width', 'gap'}]` for each class
all of whose nets are legs of pairs, the P or N standing anywhere in the name
(`IO_L10_P_35` and `IO_L10_N_35`), and for the named pairs of a class that sets a
pair width and gap of its own. `board_pairs` takes in the first of the two, the
bus step the sizes as well.

#### `find_single_ended_nets`

```python
find_single_ended_nets(pcb_data, patterns, exclude_net_ids=None)
    -> List[Tuple[str, int]]   # (net_name, net_id)
```

Pattern-matched nets (case-sensitive fnmatch on the full name) minus an
exclusion set — typically the diff-pair net IDs you just found.

### Routing-status queries

```python
get_all_unrouted_net_ids(pcb_data) -> List[int]
```

The router's candidate list for stub-proximity costs: net IDs with ≥ 2 pads
and no segments, several disconnected segment groups (via-aware), or a single
group — which it counts too, without testing whether that group reaches
every pad. So on a routed board it returns every multi-pad net; it is not a
connectivity grade. To ask whether a net is connected, use
`check_connected.check_net_connectivity`.

```python
calculate_route_length(segments, vias=None, pcb_data=None) -> float
calculate_via_barrel_length(vias, pcb_data) -> float
```

Total routed length in mm. With `pcb_data` (and a stackup), via barrel
lengths are included — this matches KiCad's track + via length. It is copper
only: KiCad also adds each pad's **pad-to-die** length (`Pad.die_length`,
#1248), which `net_match_length` below includes and this does not.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import get_all_unrouted_net_ids, calculate_route_length

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
print(f"{len(get_all_unrouted_net_ids(pcb))} candidate nets")

net = next(n for n in pcb.nets.values() if n.name.endswith('lvds_rx1_8_P'))
segs = [s for s in pcb.segments if s.net_id == net.net_id]
vias = [v for v in pcb.vias if v.net_id == net.net_id]
print(f"{net.name}: {calculate_route_length(segs, vias, pcb):.2f} mm")
```

### Per-net and pin-pair length

```python
net_copper_length(pcb_data, net_id, include_vias=True, release=None) -> float
net_copper_lengths(pcb_data, net_ids=None, include_vias=True, release=None)
    -> Dict[int, float]
length_measure_release(release=None) -> str   # the KiCad release measured as
use_length_measure_release(release)           # force one; None = installed
```

Ask "how long is net N?" directly from a parsed board, without hand-slicing
the segment lists. `calculate_route_length` above takes a **segment list**, not
a `(pcb_data, net_id)` pair — passing it a `PCBData` raises (#489 §7).
`net_copper_lengths` measures many nets in one pass over the copper.

Both report **total net copper**. That equals the signal path only on a clean
point-to-point net; on a multipoint/fly-by net, or one carrying a stub, it is
the sum of every branch and matches no path at all.

The net is measured as **KiCad's length DRC** measures it (#1313, #1432;
`kicad_net_length_nm`, `kicad_via_length`), in integer nanometres as KiCad does,
and **as the KiCad release that grades the board measures it**. KiCad changed
this measure within the 10.0 series by up to about one via barrel per via, so
each change is gated on the release that made it:

| from | the length DRC |
|---|---|
| 10.0.0 | charges a via the stackup between the outermost and innermost layers of the tracks that end exactly at its centre (both end copper layers whole); with one such track, a pad anchored at the via and not on that track's layer adds its first copper layer (a via-in-pad); a via no track ends at keeps the layers its tracks touch (one: to the via's far end; none: the whole via). Same-layer tracks merge into one run only where no other unmerged track, on any layer, ends, and an arc never merges into a run. A run that ends at a pad's anchor is cut where it leaves the pad's outline polygon (a circle pad is at least 16 inscribed sides) and measured to the anchor. |
| 10.0.2 | counts half of each inner copper layer that ends a via's span. |
| 10.0.4 | also joins a via to every track that ends inside its pad, charges a via no track ends at nothing, and cuts a run whose end lies in a via pad at the pad edge, measuring it to the via centre. |
| 10.0.5 | always adds the side layer of the pad connected to a via (an SMD or connector pad's first copper layer, a through-hole pad's footprint side), and merges arcs into runs. |
| 10.0.7 | merges same-layer tracks wherever exactly two same-layer track ends meet, also where tracks of other layers end there (at a via). |

The release is `length_measure_release()`: the installed kicad-cli's
(`installed_kicad_release()`, read once per process), held to the releases
modelled -- a newer one measures as the newest (`LENGTH_MEASURE_NEWEST`,
10.0.7), an older one as the oldest (`LENGTH_MEASURE_OLDEST`, 10.0.0) -- or the
newest with no kicad-cli. `release=` on `net_copper_length`,
`net_copper_lengths`, `kicad_net_length_nm` and `kicad_via_length`, or
`use_length_measure_release(release)` for everything after it, forces one;
`length_measure_note()` is the line check_drc prints, naming the release
measured as and the installed one when they differ. A via-in-pad on F.Cu whose
track leaves on In1.Cu is charged F.Cu to In1.Cu (from 10.0.2, to half of
In1.Cu), not the whole stack.

All of the above holds while the board's Board Setup counts via heights
("use stackup height for length calculations", `rules.use_height_for_length_calcs`
in the .kicad_pro, on by default). With it off, KiCad charges no via anything:
kicad-cli 10.0.6 reads every net of the fixture below, and two pad-to-pad chains
through vias, as its tracks plus pad-to-die exactly (#1731). The measure reads
the setting through `via_height_in_length(pcb_data)` -- the live board's on the
GUI path (`PCBData.use_height_for_length_calcs`), else the sibling project's,
else on -- and so does every via charge: the length DRC measure, the pad-to-pad
walk's barrel steps, and the router's own `calculate_route_length` /
`calculate_via_barrel_length` (group and intra-pair matching).

A board that declares no stackup has its vias charged through the default one
KiCad makes from the board's thickness (`kicad_parser.length_stackup`, #1313):
kicad-cli 10.0.6 reads the same lengths, to its four decimals, on six boards of
two and four layers (`tests/test_1313_via_height_without_stackup.py`).

Each release's measure equals that kicad-cli's `length_out_of_range` actuals,
at its four decimals, on every net it reported of three routed boards and of
`tests/fixtures/1432/length_cases.kicad_pcb` (one net per change above), for
10.0.0, 10.0.2, 10.0.4, 10.0.5, 10.0.6 and 10.0.7
(`tests/test_1432_kicad_release_length.py`, which also checks every net of a
routed board live against the installed kicad-cli). Items are taken in board
file order where KiCad takes them in memory order, which matters only where a
joint could merge either way. Not modelled: true arc length (an arc is measured
on the parser's chords, within a few um of KiCad's), oval/custom/tilted pad
outlines (the exact outline is used), and a board with no `(stackup)` block
(KiCad builds a default stack from the board thickness; here the barrel is 0).
`calculate_route_length` -- the router's own measure, used for meander sizing --
still charges the full span.

```python
pin_pair_path_length(pcb_data, net_id, pad_a, pad_b, tolerance=0.02)
    -> Optional[float]
```

Shortest **copper path between two pads** — the from-to measurement length
matching needs. Walks a weighted graph over the net's own copper: segments
carry their length, coincident endpoints, T-junctions and two same-layer
tracks that cross mid-span (#1705, `check_connected`'s X-crossing rule) join
at zero cost, and a via crosses each layer step at the stackup between the two layers (#1623;
from KiCad 10.0.2 half of each inner copper layer ending a span, so a walk
through a via is charged the span it walks). Pads and vias attach by copper
**overlap** (a track ends anywhere inside them, not on their centre), and their
own pad/barrel copper is not charged. A track joins a pad where its round end
reaches the pad's exact outline -- a rotated pad, a cap that stops short of the
edge -- as `check_connected` and KiCad join it (#1629). A track joins a via
the same way, where its copper reaches the via's (via radius plus the track's
half width), whether it ends there or passes the via mid-span (#1969): a lane
that comes back past its own via within that reach is walked through the via,
so it reads the shorter path its copper carries. A **via-in-pad** -- a
via whose copper overlaps the pad -- joins that pad on every layer both carry,
so a via in an SMD pad whose tracks leave on an inner layer reaches its pad
through the barrel (#1314; before, the pad met only track ends and such a net
read as not joined). Two of the pads whose copper touches on a shared layer
join each other (#1629: a module's two overlapping same-number pads).

When no track path joins the two pads, the net's other copper pads are
attached as well (#1867), so a path that runs **through** one is walked: a
lane that enters an in-line part's pad (an ESD device, a test point) at one
point and leaves it at another, with no track between the two. A pad the
path only passes is charged in its plane **the way a via is** (#1583): each
track is measured up to where its centreline crosses the pad's copper
outline (the exact outline: rotation, rounded corners, custom shapes), and
the walk is charged the straight line from that edge point to the pad's
centre, then from the centre straight to the edge point it leaves at. The
track inside the pad is not counted on top of that hop. Where no track
crosses the outline the hop starts at the copper the walk does meet: a
track end inside the pad or whose round end touches it, the centre of a via
whose copper overlaps it, or the centre of another passed pad whose copper
touches it. Changing layer in a drilled pad's barrel costs nothing, as in
an end pad. Before, such a path read `None` on a connected net. A length
the track copper alone gives is unchanged: the other pads are not attached
for it.

The two **end pads**, and a pad whose copper touches one of them (#1629: one
terminal, such as a module's overlapping twin of that pad), join free where
a run of track **ends** in or on them -- a track end, or a branch point
where three or more pieces meet -- and the run is measured as drawn, as
KiCad measures a run to its end. A node where a run only goes on (two
pieces: a joint or a bend) is charged its straight distance to the pad's
centre, and the run is cut where it crosses the pad's outline, so a run
that goes on to the centre is charged from the outline straight to it --
the hop KiCad measures for a run that ends at the pad's anchor (#2224).
So **where a run's segments are split does not change its length**: before,
a joint on an end pad's edge or inside it was joined free, and one straight
10 mm lane between two 2 x 1 mm pads read 10, 9 or 8 mm by where its
segment was split.

For example, a lane that enters a 1.06 x 0.65 mm roundrect pad on a
45-degree run and leaves it off its centre line through a rounded corner
is charged 0.546 + 0.562 = 1.108 mm across the pad, where the 0.184 + 0.326
mm of track inside it plus two hops from the track ends to the centre
(0.400 + 0.283 mm) read 1.192 mm.

Returns `None` when no track path joins the two pads: an unrouted or broken
net, or one whose pads meet only through a **zone** (pours are not traversed).
`0.0` means the pads' copper touches directly.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import net_copper_length, pin_pair_path_length

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
net = next(n for n in pcb.nets.values() if n.name == 'Net-(U2A-DATA_13)')
pads = pcb.pads_by_net[net.net_id]
total = net_copper_length(pcb, net.net_id)
path = pin_pair_path_length(pcb, net.net_id, pads[0], pads[1])
print(f"{net.name}: {total:.2f} mm total copper, "
      f"{'no track path' if path is None else f'{path:.2f} mm pin-to-pin'}")
# Net-(U2A-DATA_13): 15.38 mm total copper, 12.98 mm pin-to-pin
# -> 2.4 mm of that net's copper is branch/stub, not on the signal path.
```

```python
net_pads_joined(pcb_data, net_id, pads=None, tolerance=0.02) -> bool
net_match_length(pcb_data, net_id, mode='total', tolerance=0.02,
                 include_pad_to_die=True, pads=None) -> Optional[float]
pin_pair_pads(pcb_data, net_id, pads=None, tolerance=0.02, detail=None)
    -> Optional[Tuple[Pad, Pad]]
```

`net_copper_length` reports whatever copper a net has, routed or not: a net
with no copper reads `0.0` and one carrying only fanout stubs reads the stub
length. Neither is the length of a signal, so a **length-match grade must not
use it raw** (#1246). `net_pads_joined` asks the question first — are all of
the net's copper pads (NPTH and paste-only pads excluded) joined to each other
by its track copper, on the same graph `pin_pair_path_length` walks (zones are
not traversed)?

`net_match_length` is the one measurement every length-match grader uses
(`board_score.py --length-groups`, the review-routed-board recipe): total net
copper (`mode='total'`) only once `net_pads_joined` holds, or the path between
two pads of the net (`mode='pin_pair'`). `None` in either mode means "not
routed yet" (unrouted, stub-only, broken or plane-only), never `0.0`.

Which two pads `'pin_pair'` measures is `pin_pair_pads(pcb, net_id, pads)`
(#1866): `pads` when given -- two of the net's copper pads, each a `Pad` or
its `REF.PAD` label, a `ValueError` saying why when they are not. Without
it the pair is chosen from the net's **copper** pads (an NPTH hole or a
paste-only pad is no end of a lane), whatever order the board file lists
its footprints in:

- two copper pads: those two;
- three or more, all joined by track copper (`net_pads_joined`): the two
  **farthest apart along the copper** (`pin_pair_path_length` over every
  pair), the lane's ends;
- three or more, not all joined: the two whose centres are farthest apart
  in a **straight line**. A copper length is not defined for a pad no track
  reaches, and the farthest of the pairs that are joined would grade part
  of a broken lane as the whole of it; the straight line names the pair the
  routed lane will have to join, and its length reads `None` while that
  pair is apart.

Ties (lengths equal to the nanometre) go to the pair whose `REF.PAD` labels
come first in natural order (`U1.9` before `U1.10`), and the pair comes back
in that order. `detail`, when given, is
filled with `how` (`named`, `two_pads`, `farthest_along_copper`,
`farthest_straight_line`) and `ambiguous`: True when the pair was chosen
from three or more copper pads, where the lane's ends were assumed rather
than stated. `net_match_length`, `net_match_pad_to_die` and `measure_chain`
take `pads`; `board_score --length-groups` reads a group's `"pads": {net:
["REF.PAD", "REF.PAD"]}`, names the pair each net was measured between in
`measured_pads`, and names each net whose pair was chosen from three or more
copper pads, with that pair, in `ambiguous_pair` (absent when there is
none). On a net of three or more pads, name the lane's two pads.

A lane that runs through a **series part** (an AC-coupling capacitor, a series
resistor) is two or more nets, and every per-net grade measures each alone.
`chain_length.measure_chain(pcb, nets)` is the one end-to-end measurement
(#1799, #1812): each net by `net_match_length`, summed in `track_mm` (None
until every net is joined), each joint's part
(`series_part_between`: one footprint with exactly two copper pads, one on
each net) and its pad-centre `span_mm` reported apart and never added, and a
joint no such part bridges listed in `unbridged`. `pair_chain_skew(pcb,
p_nets, n_nets)` is a split differential signal's end-to-end skew.
`board_score --length-groups` grades a group's `chains` with it (and
`min_mm` / `max_mm` on any member), and `check_drc` grades a recorded
AC-coupled chain with it.

Both modes add the pads' **pad-to-die** length, as KiCad does (#1248): every
pad of the net in `'total'` mode (KiCad's length/skew DRC), the measured pad
pair in `'pin_pair'` mode (KiCad's tuner adds its start and end pads'). Pass
`include_pad_to_die=False` for copper only.

```python
pad_to_die_length(pads) -> float            # mm, sum of Pad.die_length
pad_to_die_delay(pads) -> float             # ps, sum of Pad.die_delay
net_pad_to_die_length(pcb_data, net_id) -> float   # every pad of the net
net_pad_to_die_delay(pcb_data, net_id) -> float
net_match_pad_to_die(pcb_data, net_id, mode='total', attr='die_length',
                     pads=None) -> float
```

`net_match_pad_to_die` is the term `net_match_length` adds in `mode`; with
`attr='die_delay'` it sums the same pads' delays (ps) instead.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import net_copper_length, net_match_length

pcb = parse_kicad_pcb('kicad_files/orangecrab_ext_pll.kicad_pcb')
nid = next(i for i, n in pcb.nets.items() if n.name == 'RAM_D8')
print(f"{net_copper_length(pcb, nid):.2f} mm of copper, "
      f"match length {net_match_length(pcb, nid)}")
# 3.64 mm of copper, match length None
# -> fanout stubs only: the net is not routed, so it has no length to match.
```

### Time domain: tuning profiles (#1846)

```python
# net_queries
kicad_net_length_parts_nm(pcb_data, segments, vias, pads, release=None)
    -> Tuple[Dict[str, int], int]     # ({copper layer: track nm}, via nm)
# tuning_profiles
read_tuning_profiles(board_path) -> (Dict[str, TuningProfile],
                                     List[(priority, class, profile)])
DelayModel(board_path, pcb_data, memberships=None)
DelayModel.profile_of(net_id) -> Optional[TuningProfile]
DelayModel.net_delay(net_id) -> (Optional[float] ps, str why)
net_time_profile(pcb_data, net_id) -> Optional[TuningProfile]
route_delay_ps(pcb_data, prof, segments, vias) -> float
```

KiCad 10 times a net with the tuning profile its net class names
(`.kicad_pro`: `tuning_profiles.tuning_profiles_impedance_geometric[]`, and
`net_settings.classes[].tuning_profile`): a delay per signal layer and one
per mm of via, each stored in attoseconds per mm. `read_tuning_profiles`
reads them as a `TuningProfile` (`name`, `time_domain`, `layer_ps_per_mm`,
`via_ps_per_mm`, and `via_overrides`: `{(signal layer from, signal layer to,
via layer from, via layer to): ps}`, each entry as the project stores it),
with the classes that name each profile. A missing project gives
none; one that cannot be parsed gives none with a warning. The profiles are
the ones KiCad loads: a profile with a field missing or of another type (its
own five, a layer entry's six, a via override's five) ends KiCad's load of
the list, so that profile and every one after it are left out, with a
warning that names the profile and the field, and a net whose class names
one measures 0 ps as in KiCad. `unread_tuning_profiles` gives
`{profile name: why}`.

`kicad_net_length_parts_nm` is `kicad_net_length_nm` (above) in its parts:
each layer's track length and the via length, measured the same way, so a
delay can be summed per layer. `DelayModel.net_delay` is the delay check_drc
grades a `ps` length or skew rule against, as kicad-cli measures it: each
layer's track times its delay, the via length times the via delay, plus the
pads' pad-to-die delays. A layer the profile has no entry for adds nothing.
A net whose class names no profile measures 0 ps; one whose profile has
time-domain tuning off gets only its pads' pad-to-die delays. The `why`
string says which. It is None for a net whose pads are not joined by track
copper. Under a profile with via overrides, a via whose signal joins it on an
override's two signal layers, and whose own two end layers are the
override's, takes the override's delay whole in place of barrel length times
the via delay; KiCad looks an override up with each pair upper layer first,
so an entry stored the other way round never matches (`DelayModel._via_delay`;
`net_queries.kicad_net_via_parts_nm` gives each via's charged length and the
two layers it was measured between).

`net_time_profile` is the router's side (`--time-matching`): the profile of
the net when the router can time it as KiCad does (time-domain tuning on, no
via overrides), else None and the stackup is used. The board's model is
built once and kept on `pcb_data`, from `pcb_data.source_path`'s project --
on the GUI front, the project file next to the board as last saved.
`route_delay_ps` times one net's copper with a profile, without pad-to-die.

A profile also stores the track width (and, for a differential profile, the
pair gap) that meets its target impedance on each signal layer (#1936); the
`TuningProfile` carries them as `layer_width_mm` and `layer_gap_mm`, with
`differential`, and `TuningProfile.geometry(layer, in_pair)` answers `(width,
gap)` as KiCad reads an entry. They are resolved with the board's other rules:

```python
# design_rules.DesignRules
tuning_profile(net_id) -> Optional[TuningProfile]
profile_widths(net_id, layers, diff_pair=None) -> Dict[str, float]
profile_departure(kind, net_id, layer, diff_pair=None) -> Optional[str]
profiles_graded -> bool
# tuning_profiles
names_a_profile(board_path) -> bool
drawn_at_profile_lines(rules, drawn, fab_track=0.0) -> (List[str], List[str])
geometry_profiles(pcb_data, board_path) -> Dict[int, TuningProfile]
```

`DesignRules.resolve` and `draw_size` give a net its profile's width, or a pair
its gap, on a layer the profile has an entry for: over the net class, under the
custom rules, field by field, and as a minimum and a maximum only where KiCad
grades it (`profiles_graded`, or a custom rule of the kind that matches the net
too). `profile_widths` is what the route step draws, for the layers the profile
sizes; `profile_departure` says why a layer is not drawn as the project stores
it. [Tuning profiles](configuration.md#tuning-profiles-1936) has what it means
for a run.

`geometry_profiles` gives the nets whose class names a profile with widths;
`check_impedance.py` reads it to report shipped copper that is off its
profile's width or pair gap ([Impedance API](api-impedance.md)).

```python
from kicad_parser import parse_kicad_pcb
from net_queries import kicad_net_length_parts_nm
from tuning_profiles import DelayModel, net_time_profile, route_delay_ps

board = 'tests/fixtures/1846/time_rule.kicad_pcb'
pcb = parse_kicad_pcb(board)
nid = next(i for i, n in pcb.nets.items() if n.name == 'Q')
segs = [s for s in pcb.segments if s.net_id == nid]
vias = [v for v in pcb.vias if v.net_id == nid]
print(kicad_net_length_parts_nm(pcb, segs, vias, pcb.pads_by_net.get(nid, [])))
prof = net_time_profile(pcb, nid)
print(prof.name, prof.layer_ps_per_mm, prof.via_ps_per_mm)
print(f"{route_delay_ps(pcb, prof, segs, vias):.2f} ps")
print(DelayModel(board, pcb).net_delay(nid))
# ({'F.Cu': 21000000}, 0)
# PROF6 {'F.Cu': 6.0} 6.0
# 126.00 ps
# (126.0, '')
```

### Differential-pair copper: coupling and skew (#1303)

```python
diff_pair_coupling(pcb_data, p_net_id, n_net_id, gap_min=None, gap_max=None,
                   epsilon=KICAD_DRC_EPSILON_MM, index=None,
                   p_tracks=None, n_tracks=None, obstruction=True,
                   diagnostics=False) -> dict
diff_pair_skew(pcb_data, p_net_id, n_net_id, tolerance=0.02) -> dict
diff_pair_copper(pcb_data, p_net_id, n_net_id, gap_min=None, gap_max=None,
                 index=None) -> dict        # both, rounded to 0.1 um
CopperIndex(pcb_data)                       # build once per board state
```

What a pair's copper delivers, measured as KiCad's DRC measures it. Coupling
is KiCad 10.0.0's diff-pair coupling test (`drc_test_provider_diff_pair_
coupling.cpp`) in KiCad's own integer geometry (`kicad_seg.py`): for every P
track and every N track on one layer whose lines are parallel (they do not
meet inside the int32 coordinate range -- a few nm off parallel still counts),
the parts facing each other are a candidate; its gap is their distance minus
the two half widths; it counts when nothing else lies on the one line KiCad
checks between P and N (a track or via touching the span's ends, or a pad a
parent track leaves, does not block) and, given a window, the gap is in
`[gap_min - 0.5 um, gap_max + 0.5 um]`. Returns `coupled_mm`, `length_p_mm` /
`length_n_mm` (tracks only, as KiCad's test sums them), `uncoupled_mm` (=
`max(P, N) - coupled`, KiCad's `diff_pair_uncoupled` actual), `coupled_by_layer`,
`layers_p` / `layers_n`, and `arc_chords` (tracks parsed from `(arc ...)`, which
the parser linearises -- nonzero means the figures are approximate).
`diagnostics=True` adds `obstruction_detail` and changes none of those (#2214):
what KiCad's test drops of the copper that faces, and for what. `check_drc.py`
puts it on a `diff-pair-uncoupled` row whose pair runs side by side for longer
than KiCad counts. All in mm:

| Key | Meaning |
|-----|---------|
| `projected_p_mm` | P copper that runs beside N, each piece once; it is `counted_p_mm` + `uncounted_p_mm` |
| `counted_p_mm`, `counted_kicad_mm` | what KiCad counts of it, and KiCad's own sum, which counts copper beside two N tracks twice (`coupled_mm`) |
| `uncounted_p_mm`, `uncounted_clear_p_mm` | what it drops and counts through no other N track, and how much of that has nothing in the gap |
| `rejected_kicad_mm` | KiCad's sum of the stretches it drops, one for each P and N track: on a length-tuned pair several times the copper |
| `clear_p_mm`, `blocked_p_mm` | `projected_p_mm` by geometry: with nothing in the gap, and the rest |
| `spans` | one entry for each P and N track that run beside each other: `layer`, `p_uuid`, `n_uuid`, `gap_mm`, `ends` (N's two ends, then P's), `cross_section` (the line KiCad looks along), `kicad_candidate_mm`, `kicad_hits` (what touches that line), `blocked_intervals` (what stands in the gap, `from_p_start_mm` along P), `uncounted_intervals` (what the drop costs, `at` its two ends on the board), `no_open_gap` where the two touch |

An obstacle has `kind` (`seg`, `via`, `pad`), `net_id`, `uuid`, `ref` (of a pad
or a hole), `same_pair` and `shares_endpoint` (a track of the pair joined to the
one beside it); on a row of `check_drc.py` also `net`, its name. Read are tracks,
vias, pads and holes, not zone fill, and round shapes as polygons.
`diff_pair_skew` is each member's `net_match_length(mode='total')` and their
difference, `None` while a member's pads are not joined; the lengths are
measured as `length_measure_release()` (above). On a routed board and a
ten-case fixture both matched kicad-cli 10.0.0's actuals to 0.1 um.

```python
net_signal_length(pcb_data, net_id, tolerance=0.02) -> Optional[float]
```

What a net's copper will measure once the post-route cleanup has trimmed it,
read off a board that still carries the trimmings (#1303): the copper of the
pad-to-pad path of a 2-pad net (the walk `pin_pair_path_length` takes; a loop
collapses to it) together with the track pieces lying inside either pad, the
copper of a larger net with every dead-end branch trimmed, plus every pad's
pad-to-die; `None` while the pads are not joined. Intra-pair matching measures
its two legs with it. The copper it keeps is measured as KiCad's length DRC
measures it (#1623, `kicad_net_length_nm`): a run ending at a pad's anchor is
charged from the pad's outline to the anchor, copper a run carries inside a pad
is charged, and a via is charged the stackup between the layers its kept tracks
leave on. Reading the walk's own sum instead, a track node inside a pad joined
it at no cost: a pair KiCad read at 0.014 mm read 1.11 mm, and the matcher's
meander shipped it at 1.10 mm. A track ending inside a via off its centre is
given the straight line from where it enters the via's copper to the centre
(#1583) -- the line KiCad measures there (10.0.4+ cuts such a run at the via
pad and measures it to the centre; 10.0.3 joins a via only to tracks ending at
its centre), and the copper the post-route cleanup leaves: `close_soft_joints`
cuts a routed track that ends inside a same-net via off its centre back to
where it enters the via and lays a protected bridge from there to the centre
(copper the run did not lay, or an end another track shares, is bridged from
where it ends). It agrees with `net_match_length` on copper the cleanup leaves
as it is; it still leaves out what the cleanup will remove -- a dead-end branch
or a second way between two points of the path -- which KiCad charges on a board
that keeps it. A loop that meets the 2-pad path at ONE node along a segment the
path uses (a track run past a corner and back along itself, its return leg
ending on the outbound segment) is not such copper: the cleanup keeps it, and it
is charged (#1704). On copper that has shipped, measure with `net_match_length`.

The gap window is the caller's: `check_drc` and `board_score` pass the pair's
binding `diff_pair_gap` (`design_rules.DesignRules`), as KiCad does;
route_diff passes the gap it routed the pair at, up to 1.5x
(`diff_pair_custody.measure_pair_copper`), because with no maximum KiCad also
counts single-ended legs that happen to run parallel at 3-6x the gap.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import diff_pair_copper

pcb = parse_kicad_pcb('kicad_files/rp2350_fpga_eensy_prePlane.kicad_pcb')
ids = {n.name: i for i, n in pcb.nets.items()}
r = diff_pair_copper(pcb, ids['/RP2354A/USB_D+'], ids['/RP2354A/USB_D-'])
print(f"coupled {r['coupled_mm']} mm, uncoupled {r['uncoupled_mm']} mm, "
      f"skew {r['skew_mm']} mm")
# coupled 1.8 mm, uncoupled 0.7294 mm, skew 0.0366 mm
```

### Ground domains

```python
resolve_gnd_net_id(pcb_data, preferred_name=None) -> Tuple[Optional[int], Optional[str]]
ground_net_ids(pcb_data) -> List[Tuple[int, str]]
resolve_ground_domains(pcb_data) -> Dict[int, Set[str]]
ground_domain_bridges(pcb_data) -> List[Dict]
grounds_on_its_side(pcb_data, net_id) -> Optional[List[int]]
resolve_return_net_id(pcb_data, net_id=None, preferred_name=None)
    -> Tuple[Optional[int], Optional[str]]
describe_ground_domains(pcb_data, preferred_name=None) -> Optional[str]
```

`ground_net_ids` are the board's grounds (`list_nets.board_grounds`).
`resolve_gnd_net_id` gives the board-global one (explicit name > exact `GND` >
the shortest name among them). Use `resolve_return_net_id` for **return-via placement**: it
returns the ground net a given signal should return to, which on a split-ground
board is its own domain rather than one arbitrary net (#489 §5).

`grounds_on_its_side`: on a board that isolators or relays part in sides, the
grounds on the net's own side, the largest first, `[]` where that side has none;
`None` on a board of one side. A signal returns to no other, and
`resolve_return_net_id` gives `(None, None)` where there is none.

`resolve_ground_domains` maps each ground to the components returning
to it. `ground_domain_bridges` finds the single-point ties between domains
(populated 2-pad parts with one pad on each ground — ferrites, 0 Ω links, net
ties), which are excluded from domain membership so it cannot leak across the
split. `describe_ground_domains` returns a one-shot warning string when a board
has several domains and the caller has not disambiguated, else `None`.

`resolve_return_net_id` is identical to `resolve_gnd_net_id` whenever the board
has one side and fewer than two ground domains, or a `preferred_name` is given, and
falls back to it, or to the largest ground of its side, for any signal whose domain
is ambiguous.

### `expand_pad_layers`

```python
expand_pad_layers(pad_layers: List[str], routing_layers: List[str])
    -> List[str]
```

Expands KiCad wildcard layer specs (through-hole pads carry `'*.Cu'`) to the
actual routing layer names.

### Position/geometry queries

```python
find_pad_nearest_to_position(pcb_data, net_id, x, y) -> Optional[Pad]
get_chip_pad_positions(pcb_data, net_ids, min_pads=4)
    -> List[Tuple[float, float, str]]     # pseudo-stub positions on chips
find_containing_or_nearest_bga_zone(point, bga_zones) -> Optional[Tuple]
compute_routing_aware_distance(target_free_end, source_chip_center,
                               bga_zone) -> float   # path length around the BGA
```

### MPS net ordering

#### `compute_mps_net_ordering`

```python
compute_mps_net_ordering(pcb_data, net_ids: List[int],
                         center=None, diff_pairs=None,
                         use_boundary_ordering=True,
                         bga_exclusion_zones=None,
                         reverse_rounds=False,
                         crossing_layer_check=True,
                         return_extended_info=False,
                         use_segment_intersection=None)
    -> List[int] | MPSResult
```

Orders nets to minimize crossing conflicts (Maximum Planar Subset): project
each net's endpoints onto the chip boundary, detect pairs whose endpoints
interleave (they must cross), then greedily order least-conflicted first.
P/N nets of a `diff_pairs` dict are treated as single units.

With `return_extended_info=True` you get an `MPSResult` with the full
picture: `ordered_ids`, `conflicts` (layer-filtered), `geometric_conflicts`
(all crossings), `unit_layers`, `unit_to_nets`, `unit_names`,
`round_assignments`, and `num_rounds`.

```python
from kicad_parser import parse_kicad_pcb
from net_queries import find_differential_pairs, compute_mps_net_ordering

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
pairs = find_differential_pairs(pcb, ['*lvds_rx1*'])
net_ids = [i for p in pairs.values() for i in (p.p_net_id, p.n_net_id)]
order = compute_mps_net_ordering(pcb, net_ids, diff_pairs=pairs)
print("route in this order:", [pcb.nets[i].name for i in order[:6]], "...")
```

Algorithm details and strategy comparison: [Net Ordering](net-ordering.md).

## `connectivity.py`

### `find_connected_groups`

```python
find_connected_groups(segments, tolerance=COINCIDENCE_TOL,
                      layer_aware=True, vias=None)
    -> List[List[Segment]]
```

`COINCIDENCE_TOL` (0.02 mm) is the engine's one endpoint-coincidence
radius (#320); `find_stub_free_ends` and `find_connected_segment_positions`
below default to it too.

Groups segments into connected components (union-find with spatial hashing,
O(n)). With `layer_aware=True` (default), segments on different layers only
connect where a via from `vias` sits at the shared position — pass the
net's vias or stubs that merely overlap in XY will be split correctly.

```python
from kicad_parser import parse_kicad_pcb
from connectivity import find_connected_groups

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
net = next(n for n in pcb.nets.values() if n.name.endswith('lvds_rx1_8_P'))
segs = [s for s in pcb.segments if s.net_id == net.net_id]
vias = [v for v in pcb.vias if v.net_id == net.net_id]
groups = find_connected_groups(segs, vias=vias)
print(f"{net.name}: {len(segs)} segments in {len(groups)} connected group(s)")
```

One group = fully connected copper; more = stubs/partial routing.

### Stub queries

```python
find_stub_free_ends(segments, pads, tolerance=0.05,
                    coincidence_tol=COINCIDENCE_TOL)
    -> List[Tuple[float, float, str]]   # (x, y, layer)
```

Endpoints of a connected segment group that touch neither another segment
nor a pad — i.e. where the router should continue from. `tolerance` is the
pad-attach radius (an end this close to a pad centre is on the pad);
`coincidence_tol` decides whether two segment ends meet.

```python
get_stub_direction(segments, stub_x, stub_y, stub_layer, tolerance=0.05)
    -> Tuple[float, float]            # unit vector pad -> free end
get_stub_segments(pcb_data, net_id, stub_x, stub_y, stub_layer,
                  tolerance=0.05, net_segments_all=None) -> List[Segment]
get_stub_vias(pcb_data, net_id, stub_segments, tolerance=0.05) -> List[Via]
calculate_stub_length(pcb_data, net_id) -> float
calculate_stub_via_barrel_length(stub_vias, stub_layer, pcb_data) -> float
get_stub_endpoints(pcb_data, net_ids) -> List[Tuple[float, float, str]]
```

### Endpoint selection for routing

```python
get_net_endpoints(pcb_data, net_id, config, use_stub_free_ends=False)
    -> (sources, targets, error_message)
```

The router's source/target picker. Handles all the cases: two stub groups,
one stub group plus bare pads, pad-to-pad, already connected (returns an
error string). `sources`/`targets` are `(gx, gy, layer_idx, orig_x, orig_y)`
tuples — **grid** coordinates plus the original mm position.
`use_stub_free_ends=True` restricts to stub tips (diff-pair mode).

```python
get_net_routing_endpoints(pcb_data, net_id) -> List[Tuple[float, float]]
```

Simplified two-point (source/target centroid) version used for MPS crossing
detection.

```python
get_multipoint_net_pads(pcb_data, net_id, config) -> Optional[List[Tuple]]
```

Returns 3+ endpoint tuples if the net needs multi-point (MST) routing, else
`None`.

### Connectivity through zones

```python
get_copper_connected_terminal_groups(pcb_data, net_id, pad_info)
    -> Dict[int, int]
```

`pad_info` index → component ID for multipoint terminals (rows as returned
by `get_multipoint_net_pads`; real pads or stub free-ends), grouped by the
net's **existing copper** using the authoritative overlap-aware definition
(`check_net_connectivity`: cap overlap, T-junctions, zones, pad outlines).
Drives the multipoint component MST — copper the checker already grades
connected is never re-tapped (issue #317). Terminals not tied to any copper
get unique negative IDs.

```python
compute_component_mst_edges(positions, components,
                            deferred=frozenset(), passive=frozenset())
    -> List[Tuple[int, int, float]]     # (index_a, index_b, length)
```

Minimum spanning tree over connected **components** of terminals: joining N
components takes exactly N−1 edges, each realized by the closest terminal
pair (Manhattan) between the two components it joins. `deferred` names
components that are joined last, each as a branch to the nearest one already
joined, and `passive` terminals that carry no current, which an edge of the
trunk avoids where the component has another: the router gives both for a
power net, so that its trunk is laid between the pads that carry the current
(`power_paths.pads_without_current`).

### Graph/geometry helpers

```python
compute_mst_edges(points, use_manhattan=False)
    -> List[Tuple[int, int, float]]     # (index_a, index_b, length)
compute_mst_segments(points)
    -> List[Tuple[Tuple, Tuple]]        # ((x1, y1), (x2, y2))
find_connected_segment_positions(pcb_data, start_x, start_y, net_id,
                                 tolerance=None, layer=None) -> set
    # tolerance None = COINCIDENCE_TOL; crossing layers needs a same-net via
find_connected_segments(pcb_data, start_x, start_y, net_id) -> List[Segment]
segments_intersect(a1, a2, b1, b2) -> bool   # shared endpoints don't count
is_edge_stub(pad_x, pad_y, bga_zones) -> bool
```

### Example: stub anatomy of a fanned-out net

```python
from kicad_parser import parse_kicad_pcb
from connectivity import find_connected_groups, find_stub_free_ends

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
net = next(n for n in pcb.nets.values()
           if len(n.pads) >= 2 and any(s.net_id == n.net_id for s in pcb.segments))

segs = [s for s in pcb.segments if s.net_id == net.net_id]
vias = [v for v in pcb.vias if v.net_id == net.net_id]
for i, group in enumerate(find_connected_groups(segs, vias=vias)):
    ends = find_stub_free_ends(group, net.pads)
    print(f"{net.name} group {i}: {len(group)} segments, free ends: {ends}")
```

## Gotchas

- **Layer-aware grouping needs the vias.** `find_connected_groups(segs)`
  without `vias` treats a layer change as a break even if a via is there.
- **First-match-wins in `identify_power_nets`** — order patterns from
  specific to general.
- **Suffix styles never mix** in diff-pair detection; if your P/N naming is
  unconventional, use the `/identify-diff-pairs` skill (pin-function based).
- **Grid vs mm**: `get_net_endpoints` / `get_multipoint_net_pads` return
  grid coordinates (plus originals); most other functions here are mm.
