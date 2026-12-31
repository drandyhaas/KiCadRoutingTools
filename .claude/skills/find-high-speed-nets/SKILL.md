---
name: find-high-speed-nets
description: Analyzes a KiCad PCB to identify high-speed and impedance-controlled nets by looking up component datasheets via AI. Classifies nets by speed tier (ultra-high/high/medium/low), finds the antennas, radio lines and crystals from the circuit and the datasheets and records them on the board, detects other controlled-impedance nets, estimates max frequencies and rise times per interface, and recommends GND return via distances AND impedance-controlled routing: target ohms, the route.py/route_diff.py --impedance commands, and near-fab-floor width/spacing (~0.1 mm gap & clearance, impedance-derived width clamped to the floor) that override the board's Default net class for the run. Records on the board how equally long the lines of a fast link have to be, and which parts are a card's edge with contact fingers (M.2, SODIMM, PCIe, cartridge).
---

# Find High-Speed Nets

When this skill is invoked with a KiCad PCB file, perform a comprehensive analysis to identify which nets carry high-speed signals and recommend appropriate signal integrity measures.

## Step 1: Load and Extract Components

```python
import sys
sys.path.insert(0, "py_router")
from kicad_parser import parse_kicad_pcb
pcb = parse_kicad_pcb('path/to/file.kicad_pcb')

# Basic stats
print(f'Total nets: {len(pcb.nets)}')
print(f'Total footprints: {len(pcb.footprints)}')
```

Also run `list_nets.py` to get differential pairs and power nets (these inform the analysis):

```bash
python3 py_router/list_nets.py path/to/file.kicad_pcb --diff-pairs --power
```

Beside each pair that is fast by its names, its pins or its connector it prints the link
(`fast: PCIe`), read by `py_router/fast_nets.py`, the one reader of such names. Step 7 is
about how equally long the lines of these have to be.

Note: Differential pairs are handled separately by `route_diff.py`, which adds its own GND
return vias automatically. The GND via distances below are for single-ended signal vias from `route.py`.

## Step 2: Pre-Classify Nets by Name Patterns

Scan all net names (case-insensitive) to get an initial speed estimate before datasheet lookup. **A name is
a hint where to look, and proves nothing**: what the part's datasheet says (Step 4) replaces it, and a fast
line on `Net-(U3-Pad7)` is found there and not here:

```python
speed_tiers = {
    'ultra_high': {  # >1 GHz
        'patterns': ['DDR3', 'DDR4', 'DDR5', 'LPDDR', 'PCIE', 'SATA',
                     'USB3', 'SGMII', 'XGMII', 'TMDS', '10G'],
        'typical_freq_mhz': 1600,
        'typical_rise_ns': 0.3,
    },
    'high': {  # 100 MHz - 1 GHz
        'patterns': ['DDR', 'DQ', 'DQS', 'DQM', 'RGMII', 'RMII',
                     'QSPI', 'QIO', 'SDIO', 'LVDS', 'HDMI',
                     'USB', 'ETH', 'ULPI', 'EMMC'],
        'typical_freq_mhz': 200,
        'typical_rise_ns': 1.0,
    },
    'medium': {  # 10 - 100 MHz
        'patterns': ['SPI', 'SCK', 'SCLK', 'MOSI', 'MISO',
                     'CLK', 'MCLK', 'BCLK', 'JTAG', 'TCK',
                     'TDI', 'TDO', 'TMS', 'SWDIO', 'SWCLK',
                     'CAN', 'SDMMC'],
        'typical_freq_mhz': 50,
        'typical_rise_ns': 3.0,
    },
    'low': {  # <10 MHz
        'patterns': ['I2C', 'SCL', 'SDA', 'UART', 'TX', 'RX',
                     'GPIO', 'LED', 'BTN', 'SW_', 'ADC', 'DAC',
                     'PWM', 'RST', 'RESET', 'EN', 'ENABLE',
                     'IRQ', 'INT'],
        'typical_freq_mhz': 1,
        'typical_rise_ns': 10.0,
    },
}

# Build initial classification
net_speed = {}  # {net_name: (tier, interface_guess, freq_mhz)}
for net in pcb.nets.values():
    if not net.name or net.name == '':
        continue
    name_upper = net.name.upper()
    for tier, info in speed_tiers.items():
        if any(pat in name_upper for pat in info['patterns']):
            net_speed[net.name] = (tier, 'name_match', info['typical_freq_mhz'])
            break
```

Report the initial classification to the user: how many nets in each tier, which patterns matched.

## Step 3: Pre-Classify Components by Footprint and Value

Check footprint names and component values for high-speed indicators, hints again: they order the lookups of
Step 4, and a part they miss is looked up all the same:

```python
hs_component_keywords = {
    'FPGA':  ('ultra_high', 'Programmable logic - likely LVDS/DDR/SerDes'),
    'CPLD':  ('high',       'Programmable logic - check I/O speed'),
    'DDR':   ('ultra_high', 'DDR memory'),
    'SDRAM': ('high',       'SDRAM - check generation (DDR2/3/4)'),
    'LPDDR': ('ultra_high', 'Low-power DDR memory'),
    'USB':   ('high',       'USB interface - check version (1.1/2.0/3.x)'),
    'ETH':   ('high',       'Ethernet - check speed (10/100/1000)'),
    'PHY':   ('high',       'PHY transceiver - check interface type'),
    'SERDES':('ultra_high', 'Serializer/deserializer'),
    'XCVR':  ('ultra_high', 'Transceiver - multi-GHz serial'),
    'HDMI':  ('ultra_high', 'HDMI - TMDS lanes'),
}

high_speed_components = []  # [(ref, footprint, tier, notes)]
for ref, fp in pcb.footprints.items():
    name_upper = fp.footprint_name.upper()
    for kw, (tier, notes) in hs_component_keywords.items():
        if kw in name_upper:
            high_speed_components.append((ref, fp.footprint_name, tier, notes))
            break

# Also flag ICs with high pin count (>40 pins) as likely having fast interfaces
for ref, fp in pcb.footprints.items():
    if ref.upper().startswith('U') and len(fp.pads) > 40:
        if ref not in [c[0] for c in high_speed_components]:
            high_speed_components.append((ref, fp.footprint_name, 'unknown',
                                          f'{len(fp.pads)}-pin IC - needs datasheet lookup'))
```

Report components found and which need AI analysis.

## Step 4: AI Datasheet Lookup

For each IC (U*), non-trivial connector, and any component flagged in Step 3, use WebSearch
to find datasheet information about signal speeds.

### 4a. Search for Interface Speeds

```
WebSearch: "<part_value> <footprint_hint> datasheet maximum clock frequency"
```

Examples:
- `"MCF5213 ColdFire datasheet bus clock speed"` - Find MCU bus frequency
- `"XCR3256 CPLD datasheet I/O toggle rate"` - Find CPLD max speed
- `"KSZ9031 Ethernet PHY datasheet RGMII clock"` - Find PHY interface speed
- `"W25Q128 QSPI flash datasheet SPI clock frequency"` - Find flash max SPI clock
- `"FT2232H USB datasheet interface speed"` - Find USB version and speed
- `"IS42S16160 SDRAM datasheet CAS latency clock"` - Find SDRAM clock speed
- `"STM32F407 datasheet peripheral clock speeds"` - Find MCU interface speeds

### 4b. Extract Speed Information

From each datasheet result, extract:

| Field | What to Look For |
|-------|------------------|
| **Interface type** | SPI, I2C, UART, USB 2.0 HS, DDR3-1600, RGMII, etc. |
| **Max clock/data rate** | Bus clock in MHz/GHz, data rate in MT/s or Gbps |
| **Output rise time** | tr/tf in ns or ps (often in "Switching Characteristics" table) |
| **I/O standards** | LVCMOS, LVTTL, LVDS, HSTL, SSTL (for FPGAs) |

### 4c. Map to Specific Pins and Nets

For each interface found, identify which pins carry the fast signals:

```python
# Map IC interface pins to nets
for ref, fp in pcb.footprints.items():
    for pad in fp.pads:
        if pad.pinfunction:
            func_upper = pad.pinfunction.upper()
            # Check if this pin is part of a high-speed interface
            # e.g., pinfunction="SPI_CLK" on an MCU → that net is SPI speed
```

Record per-component findings:
- Component ref and value
- Each interface found: protocol, max frequency, rise time (if available)
- Which net names are associated with each interface

### 4d. Update Net Classifications

Upgrade net classifications based on datasheet findings. A datasheet-confirmed speed
always overrides the name-pattern estimate from Step 2.

## Step 4.5: The antennas, the radio lines and the crystals

No name settles what these are. A 915 MHz antenna can hang on `Net-(C7-Pad1)`; `D_SMA` is a diode; an SMA
socket may carry a slow trigger; four turns of copper on an inner layer are an antenna without a part. **You
find them from the circuit and the datasheets, and record them on the board** (`docs/circuit-record.md`).
Every later step goes by that record. Only where there is none does it go by names, as `autoroute.py` has to
when it runs by itself.

### 4.5a. What sends or receives, and the line to it

1. **The chips first.** Take every IC and module you looked up in Step 4. Does it send, receive, amplify, mix,
   switch or sense radio: a transceiver, a satellite receiver, an RFID or NFC reader, a low-noise or a power
   amplifier, an antenna switch, a lightning sensor? Its datasheet names the radio pins by number, the
   frequency, and the impedance there.
2. **The line.** From each such pin follow the net through every part in series -- a matching coil or
   capacitor, a DC block, a filter, a balun, an attenuator -- to where it ends. Parts from the line to
   ground belong to its matching and do not end it:

   ```python
   from crystals_and_antennas import in_series, roles_of
   ground, supply = roles_of(pcb)
   ids = {n.name: i for i, n in pcb.nets.items()}
   def leads_on(net, came_by=''):
       """[(the part in series, the net behind it)]"""
       return [(ref, pcb.nets[far].name) for ref, far in in_series(pcb, ids[net], came_by, ground, supply)]
   ```
3. **What it ends at.** A chip antenna (a part number: look it up), an antenna drawn in copper (one or two
   pads, and copper far past them), a coaxial connector, a pad for a wire, the radio pin of another chip.
   A module with an antenna of its own has no such line on this board; it is an antenna all the same, for
   the ground under its end.
4. **Then the other way round**, for what no chip led you to: copper drawn in turns or a meander, a coil on
   a reader's pins, a connector whose board says what it is for. `antennas(pcb)` lists what the board file
   says by itself, by a reference, a library's name, the name of a pin or of a net class:

   ```python
   from crystals_and_antennas import antennas, crystals
   for row in [*antennas(pcb), *crystals(pcb)]:
       print(row)
   ```

   **Each of its rows is a hint.** Confirm it from the circuit or throw it out, and add what it misses.

**Where a part's datasheet states a clear area** ("ground clearance", "keep-out", the drawing of the
recommended land), give it as the row's `area`: its corners in mm on this board, turned as the part stands
here, the antenna's own ground included. Without one the steps keep clear what the part or the drawing
covers, out to the board's edge, and a margin round it. A patch antenna stands on the ground it needs: give
it no `area`, and say in `why` that it is one.

### 4.5b. The crystals

Each crystal, resonator and oscillator, with its lines: from its pads to the chip's pins, and the net behind
a resistor in series with one. A module or a clock chip with the crystal inside is none.

### 4.5c. Record them

```python
from circuit_record import save_circuit
save_circuit('path/to/file.kicad_pcb', {
    'antenna': [{'part': 'AE1', 'nets': ['Net-(U4-LNA_IN)', 'Net-(AE1-FEED)'], 'chip': 'U4', 'pins': ['1'],
                 'series': ['L1'], 'ohms': 50, 'mhz': 2440,
                 'why': "U4's radio pin LNA_IN (datasheet, table 2-1) over the filter C7, L1, C9 to the printed antenna"}],
    'crystal': [{'part': 'Y1', 'nets': ['/32K_P', '/32K_N'], 'chip': 'U4', 'pins': ['21', '22'], 'mhz': 0.032768,
                 'why': "between U4's pins XTAL_32K_P and _N (datasheet, table 2-1)"}],
}, by='find-high-speed-nets')
```

Every antenna and every crystal of the board in one call, each with its `why`. `{'none': why}` for a kind you
looked for and the board has none of: no step asks its names then. `{'not known': why}` where you could not
tell. A row that names a part, a net or a pad that does not exist is refused, and nothing is recorded. Record
it on the board that the chain STARTS from. In a session that may not write files, put the same rows in the
report, and in the GUI's plan as its first step (`/plan-pcb-routing`).

**What the steps do by it, with no flag and no step of its own:**

- The lines of a crystal, and a radio line with its matching parts, are laid before the chip they begin at is
  fanned out, whole, on its own side and without a via; the route step holds the others first.
- A radio line is drawn as wide as its `ohms` ask by the board's stackup, narrower only where there is no
  room (at a fine-pitch pin), and the ground poured beside it keeps the gap that width is made for.
- No other net's track or via goes between the pads of a crystal, a coil or a filter on the part's own side,
  nor through an antenna's area on any layer, as long as it has another way; no step pours there.

So a radio line needs no `--impedance` pass. Say in the report what you recorded and from which page.

### 4.5d. Other controlled-impedance interfaces

The high-speed interfaces classified above carry standard impedance targets. Record
a target for each so the plan can route them with `--impedance`:

| Interface (detected) | Impedance target | Routed by |
|----------------------|------------------|-----------|
| Radio line (one conductor) | what Step 4.5c records, 50 ohm | every step by itself, no flag |
| Balanced radio line (a pair to a balun or a balanced antenna) | **100 ohm diff** | `route_diff.py --impedance 100` |
| USB 2.0 HS / USB 3.x | 90 ohm diff | `route_diff.py --impedance 90` |
| PCIe | 85 ohm diff | `route_diff.py --impedance 85` |
| Gigabit Ethernet / LVDS / SATA | 100 ohm diff | `route_diff.py --impedance 100` |
| DDR3/4 data & strobe | 40 ohm SE (SSTL) | `route.py --impedance 40` |
| HDMI/DP (TMDS) | 100 ohm diff | `route_diff.py --impedance 100` |

Split the result into **single-ended impedance nets** (DDR SSTL 40, a line the board's designer asks an
impedance for — these need the single-ended impedance routing step, plan-pcb-routing's Step 2b) and
**differential impedance pairs** (the rest — handled by `route_diff.py --impedance`).

> **A net class that names a KiCad 10 tuning profile needs no `--impedance`**
> (#1936): `list_nets.py --design-rules` prints `[CLASS] follows KiCad's tuning
> profile ...`, and every routing step draws its nets at the profile's width, and
> its pairs at the profile's gap, on each layer. Report such nets as sized by the
> project, not as nets that need the impedance step.

> **Stackup is required.** `--impedance` computes the trace width per layer from
> the board stackup, and so does the width of a radio line. If the board has only KiCad's default stackup (see
> `/plan-pcb-routing` Step 2 / `/recommend-stackup`), the width will be wrong —
> flag this and recommend running `/recommend-stackup` first.

> **Coplanar check (#486).** `--impedance` alone assumes a plain microstrip: the
> only ground is the plane *below*. If an outer-layer impedance net will also sit
> in a **GND pour on its own layer**, it is a coplanar waveguide, needs a
> **narrower** trace, and the plan must pass `--coplanar-gap <pour clearance>`
> matched to the plane step's `--zone-clearance`. Note per net
> whether an outer-layer pour is expected, and hand that to `/plan-pcb-routing`
> Step 2b-i, which owns the decision. (A recorded radio line needs none of this: its width is
> made for the gap the pour keeps from it.) Do **not** recommend `--coplanar-gap`
> unless a pour on that same layer is actually planned: declaring it without the
> pour leaves the trace too narrow (impedance too high).

## Step 5: Trace High-Speed Signals Through Series Passives

High-speed signals often pass through series components (termination resistors, AC coupling
caps, ferrite beads). The nets on both sides carry the same speed signal.

```python
# Build map of 2-pad series passives
series_passives = {}  # {ref: (net_a, net_b)}
for ref, fp in pcb.footprints.items():
    ref_upper = ref.upper()
    is_passive = any(ref_upper.startswith(p) and (len(ref_upper) <= 1 or
                     ref_upper[len(p):len(p)+1].isdigit())
                     for p in ['R', 'C', 'L', 'FB'])
    if is_passive and len(fp.pads) == 2:
        net_a = fp.pads[0].net_name
        net_b = fp.pads[1].net_name
        if net_a and net_b and net_a != net_b:
            series_passives[ref] = (net_a, net_b)

# BFS: propagate speed classification through series passives
# If net_a is classified high-speed, net_b inherits the same classification
from collections import deque

def propagate_speeds(net_speed, series_passives):
    # Build adjacency: net → [connected nets via passives]
    adjacency = {}
    for ref, (net_a, net_b) in series_passives.items():
        adjacency.setdefault(net_a, []).append(net_b)
        adjacency.setdefault(net_b, []).append(net_a)

    # BFS from each classified net
    propagated = {}
    for net_name, (tier, interface, freq) in list(net_speed.items()):
        queue = deque([net_name])
        visited = {net_name}
        while queue:
            current = queue.popleft()
            for neighbor in adjacency.get(current, []):
                if neighbor not in visited and neighbor not in net_speed:
                    propagated[neighbor] = (tier, f'{interface} via series passive', freq)
                    visited.add(neighbor)
                    queue.append(neighbor)

    net_speed.update(propagated)
    return propagated  # return newly classified nets for reporting
```

Report which nets were added by propagation (e.g., "Net-R1-Pad2 classified as high-speed
via series resistor R1 from SPI_CLK").

## Step 6: Generate Report

### Per-Interface Groups

Group nets by interface and source/destination components:

```
## High-Speed Net Analysis for board.kicad_pcb

### Interface Groups

**SPI bus: U1 (STM32F407) <-> U3 (W25Q128)**
- /SPI_CLK: 50 MHz (datasheet-confirmed)
- /SPI_MOSI: 50 MHz (same bus)
- /SPI_MISO: 50 MHz (same bus)
- /SPI_CS: 50 MHz (same bus)
- Speed class: Medium

**DDR3 memory: U1 <-> U5 (MT41K256)**
- /DDR_DQ0..DQ15: 800 MHz (DDR3-1600)
- /DDR_DQS0, DQS1: 800 MHz
- /DDR_CLK: 800 MHz
- /DDR_A0..A14: 800 MHz
- Speed class: Ultra-high
```

### Speed Summary Table

```
| Net Name | Interface | Component | Max Freq | Rise Time | Speed Class |
|----------|-----------|-----------|----------|-----------|-------------|
| /DDR_DQ0 | DDR3 | U1<->U5 | 800 MHz | ~0.3 ns | Ultra-high |
| /SPI_CLK | SPI | U1<->U3 | 50 MHz | ~3 ns | Medium |
| /I2C_SCL | I2C | U1<->U2 | 400 kHz | ~100 ns | Low |
```

### GND Return Via Recommendation

Based on the highest speed class found on the board:

| Speed Class | Frequency | Recommended `--gnd-via-distance` | Rationale |
|-------------|-----------|----------------------------------|-----------|
| Ultra-high | >1 GHz | the floor below (2.25 mm at the default 0.5 via / 0.25 clearance) | Return path critical; lambda/20 ~ 7 mm at 1 GHz in FR4 — but 2.0 mm, the value this row used to name, is UNDER the floor |
| High | 100 MHz - 1 GHz | 3.0 mm | Good return path, moderate density |
| Medium | 10 - 100 MHz | 5.0 mm, as a review grade: no via step | Return current less localized; `/review-routed-board` grades coverage at this distance, and `/plan-pcb-routing` runs no via step at this tier (its Step 10 rule 10) |
| Low | <10 MHz | Skip | Plane provides adequate return path |
| **Minimum physical** | any | **3 x (via_size + clearance)** | Vias cannot physically fit closer |

**The floor row is not a footnote — it outranks every row above it.** Compute
`3 x (via_size + clearance)` for the board's actual via and clearance and
recommend `max(the speed tier, that floor)`. Recommending below it asks for
vias that cannot be placed.

For this board, the tightest interface is **[interface]** at **[freq]**. At high
tier or above, with GND poured on two or more layers (a return via needs a second
layer: `/plan-pcb-routing` Step 3 of its example chain), use (`route_planes.py`
flags — the plan's finalize-planes step; the tool default is 2.0 mm):

```
--add-gnd-vias --gnd-via-distance [recommended_value]
```

**Note:** Differential pairs (detected by `/plan-pcb-routing` or `list_nets.py --diff-pairs`)
are routed with `route_diff.py`, which adds its own GND return vias automatically.
The `--gnd-via-distance` recommendation here applies to single-ended signal vias only.

**How far apart the ground's layers are tied (this skill is the ONLY thing that tightens it).**
The finishing command ties the ground of the layers with vias on every board
(`ground_finish.py`), and leaves no ground farther than 20 mm from one. At high tier or
above that is too far. So record the fast lines with the highest frequency of
interest found above, and it takes a twentieth of that wave in this board instead (pass the
frequency, not a distance):

```python
from circuit_record import save_circuit
save_circuit('board.kicad_pcb', {'fast_line': [
    {'nets': ['/DDR_CK_P', '/DDR_CK_N'], 'mhz': 800, 'why': "DDR3-1600: the clock's frequency (U3's data sheet, page 1)"}]},
    by='find-high-speed-nets')
```

Record it on the board the chain starts from. A board whose top tier is Low or Medium
needs none: 20 mm stands. The grid of `route_planes.py --stitch-vias` is not for a board that
the finishing command finishes; where one is laid without it, give it the same frequency by
`--stitch-max-freq <MHz>`.

### Impedance-Controlled Routing Recommendation (actionable)

List every controlled-impedance net found in Steps 4.5/5 with its target and the
command that routes it. The router computes the per-layer width from the board
stackup, so **a real stackup must exist first** (`/recommend-stackup`).

**Radio lines** need no command: name them, with their antenna and the page that told you,
as recorded (Step 4.5c). Every step lays them by that record.

**Single-ended impedance nets** (DDR SSTL 40 ohm, a line the designer asks an impedance for) — these need a
**dedicated `route.py --impedance` pass**, placed in the pipeline **after the
diff-pair step and before the general single-ended signal route** (a "Step 2b").
Like diff pairs, they are highly constrained (fixed width, want a short/direct path
over a clean ground reference) so they must claim their channel before the bulk
signals fill the area. They must then be **excluded from the general signal route**
(`"*" "!CLK50"` — the plane nets stay IN that route since #562: their pads weld
into the pour and the route step's in-run finalize completes them) so a later
rip-up cannot re-route the impedance nets at the wrong width, and counted as
"claimed by the impedance step" in the coverage ledger.

```bash
# Step 2b: impedance-controlled single-ended nets, on an outer layer over the GND
# pour created in Step 1; short/direct is the router default.
python3 -X utf8 py_router/route.py board_diff.kicad_pcb board_imp.kicad_pcb \
    --nets CLK50 --impedance 50 --layers F.Cu --clearance-ceiling <floor> ...
```

**Differential impedance pairs** keep being routed in the diff-pair step (Step 2),
just add `--impedance` — **and ride the fab floor for the gap and clearance,
keeping the two EQUAL:**

```bash
python3 -X utf8 py_router/route_diff.py board.kicad_pcb board_diff.kicad_pcb \
    --nets "*USB*" --impedance 90 \
    --diff-pair-gap 0.1 --clearance-ceiling 0.1 \
    --layers F.Cu In1.Cu In2.Cu B.Cu
```

(One `--impedance` per call: route each target, e.g. the 100 ohm LVDS pairs, in
its own call. In a chain the clearance floor is spelled `--clearance-ceiling`,
as `/plan-pcb-routing` does; since #530 a bare `--clearance` sets only the
Default class for the run.)

**The coupling gap may NEVER be set below `--clearance` (#441).** KiCad grades a
pair's P↔N coupling under the *plain copper-clearance rule* (P and N are different
nets), so a gap tighter than clearance is reported as a **clearance violation on
every coupled segment** — e.g. `stm32g474_fc` routed at `--diff-pair-gap 0.1
--clearance 0.15` produced 9–14 KiCad clearance errors along its USB pair. We are
not allowed to lower the board-wide clearance, so the engine now **floors the gap up
to clearance** (`route_diff` raises `diff_pair_gap` to `max(gap, clearance)` before
routing). Plan the two so this floor never has to bite: **pick `--clearance` first,
then set `--diff-pair-gap` ≥ that** — for tight coupling, put BOTH at the fab floor.
A pair whose own net class has a wider clearance gets its gap raised to it
(#530), and a `.kicad_dru` clearance rule raises the gap the same way (#1145): a
layer rule on a layer the pair routes on, or a track rule on the pair's class.
The `--impedance` widths are solved at the raised gap.

**Width and spacing: choose them near the fab floor (~0.1 mm), overriding the
net class.** The stock Default net class is usually wide (e.g. `diff_pair_gap`
0.25 mm, `diff_pair_width`/`track_width` 0.2 mm). A wide pair is a *fatter
bundle* that needs more lateral room, so on a congested board the router drops
pairs it would otherwise route — measured: on a 4-layer FPGA corpus board all 13 pairs
couple at `--diff-pair-gap 0.1`, but 2 fail at `0.25`. So for every
impedance-controlled net:

- **Spacing (`--diff-pair-gap`) and `--clearance`: the fab floor (~0.1 mm), set
  EQUAL.** Do NOT read the net-class `diff_pair_gap`; recommend the floor. Tighter
  coupling is also better signal integrity for the pair. Never recommend a gap below
  the clearance the same command uses (see the #441 note above).
- **Width: keep `--impedance` (it computes the per-layer width from the stackup
  for the target ohms at the ACTUAL, floored gap), but the result is clamped to the
  fab floor (~0.1 mm) — it will not go thinner than the board can make.** Width stays
  impedance-correct; only the gap/clearance are forced tight. **If a board forces a
  wider clearance** (so the gap floors up with it), the impedance solver is fed that
  wider gap and widens the trace to still hit the target ohms — a wider gap raises
  Z_diff, so to hold e.g. 90 Ω the trace grows. Expect the width to track the gap;
  do not hand-pin `--track-width` below what `--impedance` computes at the real gap.

**These override the net class for the run; only the clearance is written
back.** `route_diff.py`'s DRC-settings writeback lowers the Default net class
`clearance` to the clearance just routed (lower-only). The class's
`diff_pair_gap` / `diff_pair_width` are draw defaults and no routing step writes
them (#842), so after the diff-pair step the `.kicad_pro` still reads the stock
0.25 mm gap, and `route_diff.py` run WITHOUT `--diff-pair-gap` reads it back.
So every later `route_diff.py` call must pass `--diff-pair-gap` itself. What
IS recorded is each `--impedance` net's declaration (ohms, differential,
pair gap, coplanar gap; #521), so a later step touching those nets recomputes
the same widths.

| Interface | Target | Routed by | Pipeline step |
|-----------|--------|-----------|---------------|
| **Radio line (one conductor)** | **its `ohms` on record, 50** | every step by itself | none of its own |
| DDR3/4 data & strobe | 40 ohm SE (SSTL) | `route.py --impedance 40` | 2b |
| RF balanced / Ethernet / LVDS / HDMI / SATA | 100 ohm diff | `route_diff.py --impedance 100` | 2 (diff pairs) |
| USB 2.0 HS / USB 3.x | 90 ohm diff | `route_diff.py --impedance 90` | 2 (diff pairs) |
| PCIe | 85 ohm diff | `route_diff.py --impedance 85` | 2 (diff pairs) |
| SPI / I2C / UART / GPIO | not impedance-controlled | general `route.py` | 3 (signal) |

## Step 7: Record how equally long the lines of a fast link have to be

The two lines of a fast pair have to arrive together, and the bits of a parallel bus with the
clock they are read by. The last step of a routed board (`match_lengths.py`, run by
`autoroute.py` and by its `--finish`) draws the short ones out in meanders. By itself it
evens out each pair that `list_nets.py` calls `fast`, to 0.1 mm, the bytes and addresses
of a DDR memory, and the lanes of a MIPI, HDMI or LVDS link with the clock pair beside them, to
10 ps, where the nets' names tell them (`docs/matched-lengths.md`, "The lanes of a link"). For everything else, and where the parts ask for another number, it reads
what you record here, so look it up while you have the datasheets open:

- **Where it stands:** the layout guide of the chip or module, or its datasheet's chapter on
  layout: "length matching", "intra-pair skew", "trace length mismatch", "skew between data
  and clock".
- **Record a pair** where the guide gives another number than 0.1 mm, and where a pair is
  fast and `list_nets.py` does not say so (a name without its link, a module's bare pin
  names). Not USB 2, CAN, RS-485 or an amplifier's inputs, unless their part's guide asks for it.
- **Record the lanes of a link** whose names do not say that they are one (a module's bare pin
  names, a link that comes to its connector through parts in series), and where the guide
  gives another number than 10 ps: all its nets, `by` the two of the clock pair, `tolerance_ps`.
- **Record a bus of single nets** (RGMII, ULPI, SDIO, QSPI, a parallel camera) where the guide
  says how far a bit may be from its clock: `by` names the clock. In ps the nets have to begin
  at one part; where each goes on through a resistor of its own, name the longer halves.
- **In the guide's own unit:** `tolerance_ps`, or `tolerance_mm` (1 mil is 0.0254 mm). `why`
  says where it is written.

```python
from fast_nets import save_length_groups
save_length_groups('path/to/file.kicad_pcb', {
    'MIPI camera': {'nets': ['/CSI_CLK_P', '/CSI_CLK_N', '/CSI_D0_P', '/CSI_D0_N'],
                    'tolerance_mm': 0.15, 'within_pairs': True, 'why': 'layout guide, page 31'},
    'RGMII receive': {'nets': ['/RXC', '/RXD0', '/RXD1', '/RXD2', '/RXD3', '/RX_CTL'],
                      'tolerance_ps': 50, 'by': ['/RXC'], 'why': 'PHY datasheet, table 9'},
})
```

It writes the board's own records (`length_groups` in the sibling `.kicad_pro`'s
`kicad_routing_tools`), which every later step's output carries, and replaces what was recorded
before: give all groups in one call. It refuses a net that is not on the board and says why. Record it on
the board that the chain STARTS from. In a session that may not write files, skip this step and
list the groups in the report: the names are then all that the last step goes by. The fields:
`docs/matched-lengths.md`, "What a datasheet asks for".

Report what you recorded, a line a group: its nets, the number, the source.

## Step 8: Record which parts are a card's edge

A module or card that plugs into a socket (M.2, SODIMM, PCI Express, a game cartridge) makes
its contacts of its own copper: rows of fingers at the board's edge, over which the socket's
springs wipe. A via in a finger or between two spoils the card, and so does another net's track
there. Every step keeps that strip clear on the parts it knows to be such an edge
(`docs/configuration.md`, "Edge Connector Fingers"). KiCad's own footprints say it by the type of
their pads (`connect`) and need nothing from you. Of an edge drawn with plain pads (`smd`)
nothing on the board says it, and no program can tell: a connector SOLDERED at the edge has the
same rows of pads. You tell the two apart, by what the part is. This lists the parts with eight
pads and more that have no hole, fewer than any such edge has:

```python
import re
from kicad_parser import iter_footprint_blocks
text = open('path/to/file.kicad_pcb', encoding='utf-8').read()
said = {key: ' '.join(re.findall(r'\((?:descr|tags|property "[^"]*") "([^"]{4,})"', block))
        for _start, _end, block, _ref, key in iter_footprint_blocks(text)}
for ref, fp in sorted(pcb.footprints.items()):
    pads = [p for p in fp.pads if not p.drill]
    if len(pads) >= 8:
        print(ref, '|', fp.value, '|', fp.footprint_name, '|', len(pads), 'pads', {p.pad_type for p in pads},
              '| 3D model' if fp.has_model else '|', said.get(ref, '')[:200])
```

- **A card's edge:** its value, library name, description or symbol says that it is the card's
  side of the connection ("PCB edge", "card edge", "gold fingers", a module's key), or the board
  itself is such a card (a module, an adapter card, a cartridge) and this is the row it plugs in
  with. Nobody buys this part or solders it on: it has no part number and rarely a 3D model.
- **None:** a socket or a receptacle, however near the edge it stands, one "edge mount" or
  "straddle mount" too: it has a maker and a part number, and its pins are soldered to those pads.
  The word "edge" in its name alone says no more than where it is mounted.
- **Where the name leaves it open**, look it up: the part number, or for a part without one the name
  of its library.
- **Where you cannot tell**, record nothing and say in the report what you could not settle.
- **Where the board has none**, there is no call to make.

```python
from card_edges import save_card_edges
save_card_edges('path/to/file.kicad_pcb', {
    'J1': 'mini PCI Express card edge, 52 fingers: so its library name says, and the board is such a radio card',
})
```

One line a part: what it is, and what told you. It goes into the project beside the board
(`card_edges` in the `.kicad_pro`'s `kicad_routing_tools`, with the length groups), which every
later step's output carries, and replaces what was recorded before: give all parts in one call
(`{}` takes a wrong record back). A record goes before every name: only where there is none do the
steps take a part for a card's edge because its library calls it one, so leave none out. It refuses a part that is not on the board. Record it on the
board that the chain STARTS from. In a session that may not write files, skip the call and name
the parts in the report.

Report the parts recorded and what told you, and say so where the board has none.

## Important Notes

1. **Datasheet results override name-pattern guesses** - A net named "CLK" could be 1 MHz
   or 1 GHz; the datasheet determines the actual speed
2. **Check all ICs, not just the obvious ones** - A "simple" MCU may have USB HS, SDIO,
   or QSPI peripherals running at hundreds of MHz
3. **Series passives propagate speed** - The net on the other side of a termination resistor
   or AC coupling cap carries the same speed signal
4. **Use the tightest distance** - If the board has both DDR3 (ultra-high) and I2C (low),
   the GND return via distance should be set for the DDR3 signals (the
   `3 x (via_size + clearance)` floor: 2.25 mm at the default 0.5 via / 0.25 clearance)
5. **Diff pairs are separate** - `route_diff.py` handles GND return vias for differential
   pairs independently; this analysis is for single-ended vias from `route.py`
6. **When in doubt, include GND return vias** - They cost only board space; omitting them
   on a board that needs them causes signal integrity and EMI problems
7. **A radio line is no "fast logic"** - no name and no tier shows it. Find it by the circuit, from the
   chip's radio pin to the antenna (Step 4.5), and record it: every step lays it by that record. It wants a
   real stackup first. A balanced antenna port is a pair of 100 ohm, by `route_diff.py`.
8. **Impedance width needs the stackup** - `--impedance` is meaningless on KiCad's default
   stackup; run `/recommend-stackup` before any impedance-controlled routing.
