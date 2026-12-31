# Impedance API (`impedance`)

Characteristic-impedance formulas (IPC-2141 style), inverse solving (width
for a target impedance), stackup integration, and propagation-delay
calculation. This module powers `--impedance` routing and `--time-matching`.

Units: dimensions in mm, impedance in Ω, time in ps.

Examples run from the repository root with the engine directory on the
import path: `PYTHONPATH=py_router python3 <your script>` (see the
[overview](python-api.md)).

## Contents

- [Closed-form formulas](#closed-form-formulas) (no board needed)
- [Coplanar waveguide over ground](#coplanar-waveguide-over-ground) (#486)
- [Width for a target impedance](#width-for-a-target-impedance)
- [Stackup-aware calculations](#stackup-aware-calculations) (from a parsed board)
- [Propagation delay](#propagation-delay)
- [Reports](#reports)
- [What the model assumes](#what-the-model-assumes) — **read this before trusting a number**

## Closed-form formulas

Pure functions of geometry and dielectric — usable standalone:

```python
microstrip_z0(w, h, t, er, mask_t=0.0, mask_er=0.0) -> float   # outer layer, IPC-2141
stripline_z0(w, h, t, er) -> float             # symmetric inner layer
stripline_z0_asymmetric(w, h1, h2, t, er) -> float
differential_microstrip_z0(w, s, h, t, er, mask_t=0.0, mask_er=0.0) -> (zdiff, zodd)
differential_stripline_z0(w, s, h, t, er) -> (zdiff, zodd)
differential_stripline_z0_asymmetric(w, s, h1, h2, t, er) -> (zdiff, zodd)
```

- `w` — trace width
- `s` — edge-to-edge spacing (differential)
- `h` — dielectric height to the reference plane (`h1`/`h2`: to the upper
  and lower planes for asymmetric stripline)
- `t` — copper thickness
- `er` — relative permittivity (FR4 ≈ 4.3)
- `mask_t`, `mask_er` — solder mask over a microstrip: thickness and
  permittivity (0 = bare). The mask coats the trace and the dielectric beside
  it and lowers Z0: KiCad's default 10 µm / Er 3.3 mask takes 2–5% off a trace
  on 0.1 mm prepreg, 25 µm up to 8% off a pair. `solder_mask_epsilon_eff`
  holds the correction, a fit to a 2-D field solve (within 0.5% of the mask's
  effect on the reference rows in `tests/test_solder_mask_impedance.py`; it is
  poorest where the mask fills a pair's whole gap, gap ≤ 2 × mask).

```python
from impedance import microstrip_z0, differential_microstrip_z0

# 0.3mm trace over 0.2mm FR4, 35um copper
print(f"Z0 = {microstrip_z0(0.3, 0.2, 0.035, 4.3):.1f} ohms")

zdiff, zodd = differential_microstrip_z0(0.2, 0.15, 0.1, 0.035, 4.3)
print(f"Zdiff = {zdiff:.1f} ohms (Zodd = {zodd:.1f})")
```

## Coplanar waveguide over ground

A trace running *through a ground pour on its own layer* is not a microstrip.
The side copper adds capacitance and pulls Z0 down — hard. On a 0.2 mm
dielectric a 0.36 mm trace is ~50 Ω as a microstrip but only ~34 Ω with ground
0.1 mm away on each side. Routing a microstrip-derived width through a pour is
the error #486 describes.

```python
cpwg_z0(w, s, h, t, er) -> float                    # grounded CPW (CBCPW)
cpwg_epsilon_eff(w, s, h, t, er) -> float
cpwg_applies(s, h, ratio_limit=3.0) -> bool
differential_cpwg_z0(w, s_pair, s_gnd, h, t, er) -> (zdiff, zodd)
complete_elliptic_k(k) -> float                     # K(k), by AGM
```

- `s` — **side gap**, trace edge to coplanar ground edge
- `s_pair` / `s_gnd` — P-to-N spacing vs. the gap to coplanar ground

The model is the standard conformal-mapping solution (Ghione & Naldi; Simons,
*Coplanar Waveguide Circuits, Components and Systems*, ch. 3). Two limits fall
straight out and are pinned by the unit tests: `h → ∞` (no plane below) gives
the ungrounded-CPW value `(er+1)/2`, and `h → 0` gives `er`.

```python
from impedance import cpwg_z0, microstrip_z0, cpwg_applies

for gap in (0.1, 0.2, 0.4, 1.0):
    print(f"gap {gap}mm: Z0 = {cpwg_z0(0.36, gap, 0.2, 0.035, 4.3):5.1f} ohm"
          f"  (coplanar-coupled: {cpwg_applies(gap, 0.2)})")
print(f"microstrip:  Z0 = {microstrip_z0(0.36, 0.2, 0.035, 4.3):5.1f} ohm")
```

**Domain.** Accurate while the side gap is comparable to or smaller than `h`.
As `s/h` grows the conformal map degrades — it does *not* converge cleanly to
the microstrip answer but drifts toward `er_eff → er`. Use `cpwg_applies()`
(default: `s ≤ 3h`) to decide which model governs rather than trusting
`cpwg_z0` at a wide gap.

`differential_cpwg_z0` is an **approximation**, in the same spirit as
`differential_microstrip_z0`: single-ended CPWG impedance reduced by the
edge-coupling factor for the pair spacing. A full treatment needs the coupled
six-conductor map. It captures the first-order effect — coplanar ground pulls
Zdiff down just as it pulls Z0 down.

### Declaring coplanar routing

Because the pour does not exist when `route.py` runs, the gap is a
**declaration**, not something the router can measure:

```bash
# 1. route, declaring the intended gap (narrower trace than microstrip)
python3 py_router/route.py board.kicad_pcb routed.kicad_pcb \
    --impedance 50 --coplanar-gap 0.2 --coplanar-nets "RF_*"

# 2. pour the plane with a MATCHING zone clearance
python3 py_router/route_planes.py routed.kicad_pcb poured.kicad_pcb \
    --nets GND GND --plane-layers F.Cu B.Cu --zone-clearance 0.2

# 3. verify the declaration actually held
python3 py_tools/check_impedance.py poured.kicad_pcb --coplanar-gap 0.2
```

Omitting `--coplanar-nets` treats every net in the call as coplanar.
`route_diff.py` takes `--coplanar-gap` but has no `--coplanar-nets`: the
diff engine bakes one width per layer into the obstacle map, so split
interfaces into separate calls to mix.

Nothing enforces the gap during routing — a coplanar-declared net whose pour
never arrives is simply routed at a width that assumes a ground it does not
have. Step 3 is what catches that. A line landing on a pad wider than itself
reads a wider gap over the pad and just past it, where the pour keeps its
clearance from the PAD; that length is reported as `at its own pad` and does
not break the declaration (#1582), while a pad with no pour beside it does.

KiCad fills a pour at the larger of its zone clearance and the net class of
each item it clears, so a line whose net class is the declared gap gets that
gap from a pour whose zone clearance is below it. Step 3 reads the gap at exact
distance on the fill stored in the board (#1624), as `fill_for_delivery.py`
writes it; on a board with no stored fill it reads the fill model at the
project's class clearances, to within half a model cell, and says so. It runs
no refill: fill the board first to grade on KiCad's own fill.

## Width for a target impedance

Bisection solvers over the formulas above (search range 0.05–5.0 mm; return
0 when the target is unreachable):

```python
microstrip_width_for_z0(z0_target, h, t, er,
                        tolerance=0.1, max_iterations=50,
                        mask_t=0.0, mask_er=0.0) -> float
stripline_width_for_z0(z0_target, h, t, er,
                       tolerance=0.1, max_iterations=50) -> float
differential_microstrip_width_for_z0(zdiff_target, s, h, t, er,
                                     tolerance=0.5, max_iterations=50,
                                     mask_t=0.0, mask_er=0.0) -> float
differential_stripline_width_for_z0(zdiff_target, s, h, t, er,
                                    tolerance=0.5, max_iterations=50) -> float
stripline_asymmetric_width_for_z0(z0_target, h1, h2, t, er,
                                  tolerance=0.1, max_iterations=50) -> float
differential_stripline_asymmetric_width_for_z0(zdiff_target, s, h1, h2, t, er,
                                               tolerance=0.5, max_iterations=50) -> float
cpwg_width_for_z0(z0_target, s, h, t, er,
                  tolerance=0.1, max_iterations=50) -> float
differential_cpwg_width_for_z0(zdiff_target, s_pair, s_gnd, h, t, er,
                               tolerance=0.5, max_iterations=50) -> float
```

```python
from impedance import microstrip_width_for_z0
w = microstrip_width_for_z0(50.0, h=0.2, t=0.035, er=4.3)
print(f"50 ohm microstrip needs w = {w:.3f} mm")
```

`IMPEDANCE_WIDTH_SCALE` is **1.0** as of #486. It used to be 0.90, described as
compensating for formulas that "overestimate width". That diagnosis was
backwards: `microstrip_z0`'s thickness correction applied the full *air-medium*
width widening inside the dielectric, which under-reported Z0 and made the
solver return traces ~12% too narrow on a 0.1 mm dielectric — and the 0.90
scale then narrowed them another 10% in the **same** direction. Combined, a
nominal 50 Ω trace came out at 0.144 mm (≈54 Ω), where a 2-D field solve puts
50 Ω at 0.1695 mm.

With the Hammerstad–Jensen correction in place (#486, then #2157), solved
widths land within ~1% of a 2-D field solve across h = 0.1–1.6 mm, so no fudge
is warranted. The constant is kept as the documented knob for biasing widths to
a fab's measured coupon data.

## Stackup-aware calculations

These read geometry and Er from the parsed board's stackup
(`pcb.board_info.stackup`); a dielectric with no Er in the stackup counts as
4.0. A board with no stackup at all gets no impedance answer here — see
[Gotchas](#gotchas).

```python
get_layer_impedance_params(pcb, layer_name) -> Optional[LayerImpedanceParams]
```

Resolves a copper layer to its impedance context: copper thickness,
dielectric height(s), Er, and whether it's microstrip (outer) or stripline
(inner). `LayerImpedanceParams` fields: `layer_name`, `copper_thickness`,
`dielectric_height`, `dielectric_constant`, `is_outer_layer`,
`height_above`, `height_below`, `er_above`, `er_below`, `mask_thickness`,
`mask_er`. An outer layer carries its side's solder mask from
`pcb.board_info.solder_masks` (`{'F.Mask': (thickness, er), ...}`, read from
the stackup; Er 3.3, KiCad's default, when the mask declares none); inner
layers carry 0. Set the mask's thickness to 0 in Board Setup → Board Stackup
to size an outer layer without it. `None` when the board has no stackup or
the layer is not a copper layer in it.

```python
calculate_impedance_for_layer(pcb, layer_name, trace_width,
                              spacing=0.0, coplanar_gap=0.0) -> dict
```

Impedance of a given width on a given layer. Returns
`{'layer', 'is_microstrip', 'z0', 'params'}` plus `'zdiff'`/`'zodd'`
when `spacing > 0`, or `{'error': ...}` when the layer is not in the
stackup. Picks microstrip vs stripline automatically, and the
asymmetric stripline formula when the two plane distances differ by > 10%
(`is_asymmetric_stripline`). `coplanar_gap > 0` models an OUTER layer as
CPWG instead of microstrip (and adds `'is_coplanar'`, `'coplanar_gap'`); it
is ignored on inner layers, where the two planes dominate.

```python
calculate_width_for_impedance(pcb, layer_name, target_z0,
                              spacing=0.0, is_differential=False,
                              coplanar_gap=0.0) -> dict
```

Inverse: returns `{'calculated_width_mm', 'calculated_width_mils',
'verified_z0', 'is_coplanar', ...}` (or an `'error'` key).

```python
differential_gap_for_impedance(pcb, layer_name, trace_width, target_zdiff,
                               min_gap, max_gap,
                               coplanar_gap=0.0) -> Optional[Tuple[float, float]]
```

The other inverse, at a fixed width (#1747): the P/N gap in
`[min_gap, max_gap]` that holds `target_zdiff`, with the differential
impedance there, as `(gap, zdiff)`. Where no gap in the range reaches the
target, the nearest end comes back with its own impedance -- `min_gap` when
even it leaves the pair above the target (a narrow trace's own Z0 holds Zdiff
up), `max_gap` when the pair is below it there. The gap is rounded up to
0.1 µm, so it never drops under `min_gap`; `None` when the layer has no
impedance model. `route_diff` uses it for a pair narrowed to fit.

```python
calculate_layer_widths_for_impedance(pcb, layers, target_z0,
                                     spacing=0.0, is_differential=False,
                                     fallback_width=0.1,
                                     min_width=0.0,
                                     coplanar_gap=0.0,
                                     floor_desc="--track-width; lower it to reach the target",
                                     clamp_report=None,
                                     unsolved_report=None) -> Dict[str, float]
```

The function impedance-controlled routing actually uses: width per layer
(`IMPEDANCE_WIDTH_SCALE`-scaled, clamped to `min_width`, `fallback_width` on
failure), ready to assign to `GridRouteConfig.layer_widths`. Pass a dict as
`clamp_report` to collect `{layer: [solved_mm, floor_mm]}` for every clamped
layer — the routing engines forward it to `JSON_SUMMARY` as
`impedance_width_clamped` (#610). `floor_desc` names `min_width`'s source in
the clamp warning. Pass a list as `unsolved_report` to collect the layers
that fell back to `fallback_width` because nothing could be solved (#906): a
fallback and a solved width are the same kind of number, so a caller asking
whether the impedance was ACHIEVED reads this, not the widths.

```python
impedance_width_floor(track_width, width_from_class,
                      copper_layer_count) -> Tuple[float, str]
```

The `min_width` the engines pass (#610): an explicit `--track-width`
(`width_from_class=False`) is honored verbatim; with the flag omitted the
impedance request sets the floor it implies, bounded below only by the active
fab tier's track minimum — so `--impedance 90` alone yields 90 Ω geometry
instead of being silently clamped to the 0.3 mm default width. A net with a
STORED declaration has the fab floor in `route.py` whatever that step's
`--track-width`, which sizes the nets without an impedance. Returns
`(floor_mm, floor_desc)`.

```python
from kicad_parser import parse_kicad_pcb
from impedance import calculate_layer_widths_for_impedance

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
layers = pcb.board_info.copper_layers
widths = calculate_layer_widths_for_impedance(pcb, layers, target_z0=50.0)
for layer, w in widths.items():
    print(f"{layer:8s} -> {w:.3f} mm for 50 ohms")
```

## Propagation delay

For time matching (`--time-matching`): signals travel faster on outer
layers (microstrip, part of the field in air) than inner ones (stripline).

```python
get_layer_epsilon_eff(pcb, layer_name, width=0.0, side_gap=0.0) -> float
get_layer_ps_per_mm(pcb, layer_name, net_id=None, width=0.0) -> float
microstrip_delay_epsilon_eff(w, h, t, er, mask_t=0.0, mask_er=0.0) -> float
get_via_barrel_epsilon_eff(pcb, layer1, layer2) -> float
delay_stackup(pcb) -> List[StackupLayer]
calculate_route_propagation_time_ps(segments, vias=None,
                                    pcb_data=None) -> float
```

`get_layer_epsilon_eff` is `er` on an inner layer. On an outer one it is
`microstrip_delay_epsilon_eff` at the trace's `width`
(`NOMINAL_TRACE_WIDTH_MM`, 0.15, where none is given): Hammerstad-Jensen's with
the copper's thickness, times what the solder mask adds. Against a 2-D field
solve of eleven cross-sections it is 0.1 to 0.7 % low on a bare board and 0.4
to 2.1 % low under a mask, half of that in the delay. Under the mask an outer
layer is 11 to 19 % faster than an inner one of the same er; Micron's technical
note TN-41-13 (DDR3 Point-to-Point Design Support, Rev. B 08/13, page 11) says
"usually amounts to a 10% decrease". (It used to be the flat `(er+1)/2`, a track
of no width with no mask on it: 21 % faster.) With a `side_gap` close enough to
matter (`cpwg_applies`) it is the CPWG value, which knows no mask.

A board whose stackup nobody set (none, KiCad's even split of the thickness, or
a dielectric thinner than any film) is read by a nominal one of its thickness
(`delay_stackup`: er 4.5, the outer layers of a board of four and more 0.2 mm
over the next): an assumption, but a speed hangs on er and little else. A layer
that is in no stackup reads 4.0.

`calculate_route_propagation_time_ps` sums per-segment delay by layer and
width plus via barrel delays (a through via's barrel is the whole stack,
whatever layer pair it carries). Without `pcb_data` it assumes an outer layer
of a nominal two-layer board (5.7 ps/mm) everywhere.

**Tuning profiles (#1846).** When the net's class names a KiCad 10 tuning
profile with time-domain tuning on and no via overrides
(`tuning_profiles.net_time_profile`, read from the board's sibling
`.kicad_pro`), both functions use the profile instead of the stackup, which
is how KiCad's DRC times the net. `get_layer_ps_per_mm` given a `net_id`
returns the profile's delay for the layer, 0.0 for a layer the profile has
no entry for; without a `net_id`, or for a net with no such profile, it is
the stackup's, as before. `calculate_route_propagation_time_ps` does the
same for copper of ONE net (`tuning_profiles.route_delay_ps`: each layer's
track length times its delay, plus the via length as the length DRC charges
it -- the span the via joins, not the whole stack -- times the via delay).
Copper of several nets, or of a net with no such profile, is timed from the
stackup. Pad-to-die delays are added by the caller in both cases. The
functions are listed under [Time domain: tuning profiles](api-net-analysis.md#time-domain-tuning-profiles-1846).

```python
from kicad_parser import parse_kicad_pcb
from impedance import get_layer_ps_per_mm, calculate_route_propagation_time_ps

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
for layer in pcb.board_info.copper_layers:
    print(f"{layer:8s} {get_layer_ps_per_mm(pcb, layer, width=0.1):.2f} ps/mm")

net = max(pcb.nets.values(), key=lambda n: sum(
    1 for s in pcb.segments if s.net_id == n.net_id))
segs = [s for s in pcb.segments if s.net_id == net.net_id]
vias = [v for v in pcb.vias if v.net_id == net.net_id]
print(f"{net.name}: {calculate_route_propagation_time_ps(segs, vias, pcb):.1f} ps")
```

### What runs beside a track (`signal_time`)

A meander delays a signal by less than its copper: in the next arm the signal
runs the other way, so neighbouring arms weaken each other's field. Tracks of
0.1 mm, 0.1 mm over their plane, arms 2 mm long; as this module has it, and as an
edge sent through the meander's coupled lines says:

| Arms apart, edge to edge | 0.1 mm (one width) | 0.2 mm | 0.3 mm |
|---|---|---|---|
| Delay lost, outer layer | 25 %, 29 % | 13 %, 13 % | 7 %, 7 % |
| Delay lost, inner layer | 24 %, 30 % | 12 %, 16 % | 6 %, 8 % |

(H. Johnson, "Serpentine Delays", EDN, 5 February 2001: "the net reduction in
delay can be as great as four times the NEXT coefficient".) The two tracks of a
pair, whose field lies between them, are 2 to 5 % faster on an outer layer than
a single track. `calculate_route_propagation_time_ps` counts the arms;
`signal_time` has both, from one pad of a net to another:

```python
from kicad_parser import parse_kicad_pcb
from signal_time import SignalTime

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
times = SignalTime(pcb)
net, pads = next((n, p) for n, p in sorted(pcb.pads_by_net.items())
                 if n and len(p) == 2 and times.way(n, *p))
way = times.way(net, *pads)              # tracks, vias, the ways inside the parts
print(f"{pcb.nets[net].name}: {way.mm:.2f} mm of track, {times.of(way):.1f} ps")
```

`times.of(way, mate)` with the way of its partner times one track of a pair.
`impedance.shared_field(params, width, apart)` is what two tracks beside each
other share of their fields, from which both follow. KiCad counts neither: a net
timed by a tuning profile is timed as KiCad times it.

## Reports

```python
from kicad_parser import parse_kicad_pcb
from impedance import print_stackup_impedance_table, print_impedance_routing_plan

pcb = parse_kicad_pcb('kicad_files/routed_output.kicad_pcb')
print_stackup_impedance_table(pcb, trace_width=0.15, spacing=0.15)
print_impedance_routing_plan(pcb, pcb.board_info.copper_layers, target_z0=50.0)
```

Human-readable tables: Z0/Zdiff per layer at a given geometry, and the
per-layer width plan for a target impedance (the same output `route.py
--impedance` prints). `print_impedance_routing_plan` also takes `spacing`,
`is_differential`, `min_width` (marks a clamped layer) and `coplanar_gap`,
as `calculate_layer_widths_for_impedance` does.

## Gotchas

- **No stackup → no impedance.** On a board without a stackup section
  `get_layer_impedance_params` returns `None`, the `calculate_*` functions
  return `{'error': ...}`, and `calculate_layer_widths_for_impedance` gives
  every layer `fallback_width` (and lists it in `unsolved_report`). The
  routers (`route.py`, `route_diff.py`) print "No stackup found in PCB file.
  Using fixed track width." and, from `achievability_note`, the width the
  target would need on a `nominal_stackup` (1.6 mm FR4, Er 4.5), set against
  the gap between the pins the nets leave from (`tightest_pin_gap`, #909) — an
  assumption, printed as one; nothing writes that stackup. The delay
  functions read such a board by a nominal stackup (`delay_stackup`). Run `/recommend-stackup` to set up a real stackup
  first.
- **`IMPEDANCE_WIDTH_SCALE` is 1.0** (#486) and applies only in
  `calculate_layer_widths_for_impedance` and `print_impedance_routing_plan`,
  not in `calculate_width_for_impedance` or the raw solvers.
- **These are closed-form approximations** (IPC-2141 / Hammerstad), good to
  a few percent in normal geometries — fine for routing decisions, not a
  substitute for your fab's impedance calculator on critical interfaces.

## What the model assumes

Every number here rests on assumptions the formulas cannot check. #486 exists
because two of them were silently wrong on real boards.

- **The reference plane is ASSUMED, never verified.** Microstrip vs. stripline
  is chosen purely by the trace's *index in the stackup*
  (`get_layer_impedance_params`). Nothing confirms the adjacent layer actually
  has copper **under the trace's path**. A trace crossing a gap or slot in its
  reference plane still gets the ideal-plane number — the classic return-path
  discontinuity, which inflates Z0, wrecks the return current and radiates.
  `check_impedance.py` measures this on the routed board; the formulas here
  cannot.
- **The only ground in the microstrip/stripline model is the plane(s).** Side
  copper on the trace's own layer is ignored unless you use the CPWG functions
  and tell them the gap.
- **Widths are resolved per LAYER, before routing.**
  `calculate_layer_widths_for_impedance` returns a static `{layer: width}` dict,
  so it cannot react to where a trace actually ends up. That is why the coplanar
  gap is a declaration you then verify.
- **Er comes from the stackup, at one frequency.** No dispersion, no
  copper-roughness loss, no resin-content variation across the panel.
- **The solder mask is one even coat.** Microstrip and coupled microstrip, and
  the delay of an outer layer, read the stackup's mask as one conformal coat of
  its thickness everywhere (a real mask is thinner over the trace's corners and
  thicker in a tight gap). CPWG does not read it yet.
- **Asymmetric stripline uses the harmonic mean** of the two plane distances,
  and the solver and the verifier now agree on that choice
  (`is_asymmetric_stripline` is the single source of truth) on the
  single-ended **and** the differential path. Before #486 the
  solver bisected the *symmetric* model at the averaged height while the
  verifier scored the asymmetric one, so a solved width did not reproduce its
  own target — on hackrf_one's In1.Cu, 0.543 mm solved for 50 Ω verified at
  31 Ω. The correct width there is 0.287 mm. #607 was the same bug surviving on
  the *differential* path: on a 6-layer stack (0.1 mm prepreg, 0.55 mm core),
  `--impedance 90` returned 0.2385 mm on every inner layer and scored it 89.8 Ω
  when a field solver measured 67 Ω — and it erred *wide*, though a trace with
  planes on both sides must be narrower than the equivalent microstrip. It now
  solves 0.135 mm there, within ~3% of the solver-correct 0.131 mm.
- **The differential coupling factor is still calibrated for *symmetric*
  stripline.** The harmonic-mean substitution fixes the first-order error, not
  all of it: at a fixed width the asymmetric Zdiff prediction runs ~10% low
  against a method-of-moments solve. Because Zdiff is steep in `w`, the solved
  *width* is much closer (~3%), which is what routing consumes. Closing the rest
  needs a two-plane closed form or fab-calibrated tables. Treat inner-layer
  differential targets on strongly asymmetric stacks as ~5% figures, and
  confirm against your fab's coupon data when the window is tight.

A project that sized its controlled-impedance class itself (a fab or field
solver's width and gap) can keep that copper and still have it graded:
`--impedance <ohms> --impedance-declare-only` on `route.py` / `route_diff.py`
records the target (a `declare_only` net_impedance record, with each pair's
built gap) and changes no copper, and no later step recomputes widths from
it (#1630). `check_impedance.py` then reads the ohms back off the shipped
copper on this module's formulas and names a net more than 10% off.

Post-route verification lives in `check_impedance.py`:

```bash
python3 py_tools/check_impedance.py routed.kicad_pcb            # reference-plane + side-gap audit
python3 py_tools/check_impedance.py routed.kicad_pcb --json report.json
```

It reports, per net: length over a reference-plane void, plane-split crossings,
the measured coplanar side-gap distribution, and the implied Z0 error against
what the route call assumed.

For a net whose class names a KiCad 10 tuning profile it also reports the
shipped copper against the profile's own geometry (#1936): the length on layers
the profile gives a width and how much of it is drawn at another width (past
0.001 mm), the length on layers it gives none (not graded), and for a
differential profile the length that faces the partner, measured as the pair's
impedance is, and how much of that is at another gap (past 0.005 mm). A member
fanning in to its pads does not face its partner and is graded on width alone.
KiCad's own DRC reports the same copper only where its severity "Tuning profile
track geometries" is on (off by default). A net
with more than 0.01 mm off is marked `OFF PROFILE` with the layer, the drawn
value, the profile's and the length; the JSON has `totals.nets_off_profile`
and each net's `profile_*` keys. It is a disclosure and never changes the exit
code: a route step pins a profile width up at the fab floor and a gap up at
the clearance, and narrows a track that does not fit, so copper it routed can
be listed here by design (the run names each). The measurement is
`check_impedance.profile_geometry(segs, partner_segs, profile)`, the profiles
come from `tuning_profiles.geometry_profiles(pcb_data, board_path)`.

A split is a move from one piece of reference copper to another: a different
fill component, or another net's pour. Two pours of the same net that overlap
on a layer fill as one sheet of copper, so their overlapping components count
as one reference (#1299). Before that, a trace passing from one such pour's
fill to the other's was graded as a split.
