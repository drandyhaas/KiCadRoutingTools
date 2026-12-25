# RF nets (`rf_nets`, `route_rf`)

RF nets are those named `RF_*` (`RF_in`, `RF_att`, `RF_out`, `RF_PA`, ...).
Their frequency is the KiCad net-class name `RF_<freq>` in RF notation, where
the unit letter is the decimal point: `RF_145M`, `RF_435M`, `RF_2G4`, `RF_10G`.
A dual-band class lists several frequencies with `_` between them:
`RF_145_435M` is 145 MHz and 435 MHz (a unitless segment inherits the unit of
the next segment that carries one). Design frequency / fence pitch use the
highest. An `RF_*` net with no `RF_<freq>` class is an error. There is no
default frequency. Optional `rf_rules.toml` beside the `.kicad_pcb` may set
per class `impedance` (50 ohm), `line` (`cpwg` | `microstrip` | `stripline`),
`harmonic` (3) and `max_vias` (2), and a board-wide `material`. Parsing the
class name is enough to run.

```python
from rf_nets import (
    is_rf_net_name, parse_rf_freq_token, parse_rf_netclass,
    parse_rf_netclass_freqs, format_freqs,
)

assert is_rf_net_name('RF_in') and is_rf_net_name('/RF_out')
assert parse_rf_freq_token('145M') == 145e6
assert abs(parse_rf_freq_token('2G4') - 2.4e9) < 1
assert parse_rf_netclass('RF_10G') == 10e9
assert parse_rf_netclass_freqs('RF_145_435M') == (145e6, 435e6)
assert parse_rf_netclass('RF_145_435M') == 435e6
assert format_freqs((145e6, 435e6)) == '145 MHz / 435 MHz'
assert parse_rf_netclass('Default') is None
```

`collect_rf_nets(pcb, pcb_path)` reads class membership from the sibling
`.kicad_pro`. Design frequency `f_d = f_max * harmonic`. Guided wavelength
`lambda_eff = c / (f_d * sqrt(eps_eff))` with `eps_eff` from the stackup
(CPWG when `line=cpwg`). Width and gap come from `impedance.py`
(`cpwg_geometry_for_z0`).

## Laminate (`rf_materials`)

`--material` / `rf_rules.toml` `material` overlay a laminate's Dk and
dissipation factor on the board's core/prepreg layers for RF geometry only.
Copper thickness and dielectric height stay as the board declared. The
`.kicad_pcb` stackup is not rewritten. `board` (the default) uses the
stackup as written.

When the stackup already declares a different laminate (by material name or
by epsilon_r more than 10% off the preset), `route_rf` refuses the overlay
unless `--force-material` is passed.

```python
from rf_materials import lookup, apply_material
from rf_nets import RfClassRules, geometry_for_rules

assert lookup('Rogers 4350B').key == 'ro4350b'
assert abs(lookup('ro4350b').epsilon_r - 3.48) < 1e-9
assert lookup('RT/duroid 5880').key == 'rt5880'
assert lookup('Aluminum Nitride PCB').key == 'aln'
```

| key | Name | Dk | Df | Note |
|-----|------|----|----|------|
| `board` | Board stackup | (from file) | (from file) | no overlay |
| `fr4` | FR-4 | 4.5 | 0.020 | typical FR-4, ~1 GHz |
| `ro4350b` | Rogers RO4350B | 3.48 | 0.0037 | process Dk @ 10 GHz |
| `tlx` | Taconic TLX | 2.55 | 0.0019 | TLX-8 @ 10 GHz |
| `fr408hr` | Isola FR408HR | 3.68 | 0.0092 | @ 1 GHz |
| `rt5880` | RT/duroid 5880 | 2.20 | 0.0009 | @ 10 GHz |
| `ro3003` | Rogers RO3003 | 3.00 | 0.0010 | @ 10 GHz |
| `ro4003` | Rogers RO4003C | 3.38 | 0.0027 | process Dk @ 10 GHz |
| `aln` | Aluminum Nitride | 8.8 | 0.0005 | typical AlN ceramic PCB |

Aliases such as `FR-4`, `Rogers 4350B`, `Taconic TLX`, `Isola FR408HR`,
`RO4003C` resolve to those keys. Higher Dk yields a narrower 50 ohm trace
and a shorter `lambda_eff`.

The example board `kicad_files/rf_test_board/rf_test_board.kicad_pcb` has
classes `RF_450M` and `RF_144M`.

**Ground / reference pours:** the RF grade needs a poured GND neighbour next
to the RF copper. Use the copper adjacent in the stack (under the top face,
above the bottom face). Fill those zones before routing. A same-layer
coplanar pour is useful for CPWG but does **not** replace the adjacent-stack
reference plane.

`python3 py_router/route_rf.py board.kicad_pcb out.kicad_pcb` routes those
nets at that geometry. Microstrip / CPWG use the outer copper faces (first
and last in the board's copper list). `line=stripline` uses the inner copper
between those faces. Layer switch is allowed so a boxed pad can via to
another offered layer; via cost stays high so `max_vias` still grades.
**Neck-down** is on: when the full RF design width cannot escape a pad or
pinch, the same power/impedance ladder as `route.py` retries toward the fab
track floor and keeps a pad-entry neck. The RF grade still requires the trunk
at the design width; narrower copper is accepted only within the pad-entry
zone. Progress callbacks report RF-scoped status (`RF net … (i/N)`).

The step then grades the RF rules (corners, stubs, via count, reference
plane, adjacent-layer copper). A net whose copper fails a stub, T-junction,
or corner rule is re-routed as a pad-to-pad chain; a remaining free-copper
90-degree corner is mitred when the chamfer stays DRC-clean. On success the
step records the nets protected and places ground return vias plus a via
fence. A net that cannot meet the rules is named with the reason and left
unrouted. `--net-pattern`, `--material`,
`--force-material`, `--no-via-fence`, `--no-return-vias` and `--no-lock`
control the CLI. Top-level keys in `rf_rules.toml` (`net_pattern`,
`via_fence`, `return_vias`, `lock_first`, `material`) are the same settings.

Pads or footprints that already declare `(zone_connect …)` are left alone;
`stamp_rf_ground_pads_solid` only inserts a footprint-level solid join when
none is present, so a deliberate `(zone_connect 0)` is never overwritten.

```bash
python3 py_router/route_rf.py board.kicad_pcb out.kicad_pcb --material ro4350b
# when the stackup already names a different laminate:
python3 py_router/route_rf.py board.kicad_pcb out.kicad_pcb \
  --material ro4350b --force-material
```

The plugin **RF** tab drives the same engine and stores settings in
`rf_rules.toml` beside the board when **Route RF nets** runs. Shield-can
controls are a follow-up. `autoroute.py` runs `route_rf` after planes/
fanout and before differential pairs; if that step fails, RF nets fall
back to the normal `route.py` pass instead of staying excluded.

The RF tab, Auto > Autorouter, and Auto > AI Placement expose
`--rf-surrogate` (and `--rf-variants` on the RF and Autorouter tabs).
Off is the CLI default. On, those fronts call the same `batch_route_rf` /
`seat_rf_cans` / `place_simple` path as the CLI: v22_comp scoring from
live footprint placement, rotation, and RF copper paths.

## RF surrogate (`load_rf_surrogate`, `rf_surrogate`)

Published models from `Supermag/rf-surrogate-openems` predict `dS11` and
`dS21` at 145, 435, 870 and 1296 MHz. Scoring uses `models/v22_comp/`:
the 43 geometry `feature_keys` plus component placement, rotation, and
RF-path columns from that snapshot's manifest. The targets are dB deltas
from a family anchor, so they rank layouts of the same RF path; they are
not absolute S-parameters. A class frequency with no matching model is
reported and not extrapolated. `models/v22_final/` stays the 43-feature
LightGBM download.

```bash
python3 py_router/load_rf_surrogate.py
```

LightGBM is optional. The dataset and the downloaded weights are
CC-BY-NC-SA-4.0 and stay out of this repository (`.rf_surrogate/`).
Without LightGBM or without those files, RF routing and can seating keep
their current behaviour.

Board features follow the dataset `feature_definitions.md` KiCad
extractor, then the v22_comp component columns computed from the live
footprints: place, rotation, and RF-path membership from pads on RF nets.
`python3 py_router/extract_rf_features.py board.kicad_pcb
--out-dir DIR` writes `features.json` and does not modify the board.
Pass `--band` only when the band string is known. A missing key stays
null in `features.json` and scores as 0.0. The extractor does not write
`width_mm`. When the local models are present, `route_rf.py` prints the
predicted `dS11` and `dS21` for each RF net at its class frequency.

## Shield cans (`rf_cans`, `suggest_rf_cans`)

Shield-can footprints (name hint such as `Shield` / `RF_Shielding` / `BMI-S`,
or a one-net fence pad ring) get a suggested design-brief `cans[]` row.
`python3 py_router/suggest_rf_cans.py board.kicad_pcb` writes the brief only.
With `--place` / `auto_place_cans = true`, unlocked RF-stage members are seated
into can zones. Locked footprints are never moved. The RF tab exposes the same
actions when cans UI is enabled.

```bash
python3 py_router/suggest_rf_cans.py board.kicad_pcb \
  --interior-height 2.5 --source "datasheet: 2.5 mm under the lid"
python3 py_router/suggest_rf_cans.py board.kicad_pcb out.kicad_pcb \
  --interior-height 2.5 --source "datasheet" --place
```
