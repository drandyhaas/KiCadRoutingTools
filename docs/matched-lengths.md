# Matched Lengths

The bits of a byte have to arrive together with the strobe that says when to read them, and the two lines of a fast differential pair with each other, so a designer draws the short ones in meanders. `match_lengths.py` does that at the end, when every net is laid. How late the last of them is, and what ground is left beside the others, is known only then.

![Two layers of a DDR3 before and after](matched_lengths.png)

*A DDR3 between its two chips, two of the board's layers, before and after: one byte with its strobe red, the other green, the addresses and commands with the clock blue. [Try it](#try-it) on the same board.*

## Does this board get it?

| The board has | What is matched | In |
|---|---|---|
| a DDR memory | each byte with its strobe, the addresses and commands with the clock, between the controller and each memory | the time a signal takes: a bit within 10 ps of its strobe, and within 5 where there is ground; [an address within 25 ps of the clock](#why-an-address-may-be-later-than-a-bit) |
| a fast differential pair: PCIe, USB 3, SATA, HDMI or DisplayPort, MIPI, LVDS, Ethernet, a serial link or a clock | [its two lines](#the-two-lines-of-a-pair), to within 0.1 mm of each other, as KiCad's skew tuner does it | the time their copper takes, which is millimetres where both run on the same layers |
| a camera's, a display's or an HDMI link: pairs with a clock pair of their own | [each of its lanes with that clock](#the-lanes-of-a-link) | the time a signal takes: within 10 ps, and within 5 where there is ground; an HDMI lane within 50 |
| a length or a skew rule in its custom rules (`.kicad_dru`) | the nets of that rule | millimetres, as the rule says and as KiCad grades it |
| [what a datasheet asks for](#what-a-datasheet-asks-for), recorded on it by the skill `/find-high-speed-nets` | the pairs and the groups of nets named there | millimetres or picoseconds, as recorded |
| several of these | all of them: a net that a rule holds stays inside it, and comes as near to its strobe as that lets it | |
| none | nothing: the step does not run | |

A DDR is told by the names of its nets, read as the [DDR auto-grouping](length-matching.md#ddr-auto-grouping) reads them: a strobe (`DQS`), and a command that only a DRAM has (`BA`, `RAS`, `CKE`, ...). An SDRAM without strobes and a HyperRAM are slow enough to do without. `autoroute.py --dry-run` tells you: its plan has a row `lengths`, with the groups and the pairs, where there is something to match.

## Ways to run it

| You use | Do this |
|---|---|
| [`autoroute.py`](utilities.md#deterministic-plan-router-autoroutepy) | nothing: it is one of the last steps. `--no-match-lengths` leaves it out |
| its `--finish` after steps of your own | give it the board you started from, `--given BOARD`. Without that it takes every track for yours and changes none |
| the plugin's **Auto > Autorouter** tab | nothing: *Match lengths* is ticked. Untick it to leave the step out |
| the [plan-pcb-routing](claude-skills.md#plan-pcb-routing) skill | nothing: its last command runs it |
| the command line | the command below, on a board with every net laid |

```bash
python3 -X utf8 py_router/match_lengths.py routed.kicad_pcb matched.kicad_pcb --given board.kicad_pcb
```

- `--given BOARD`: the board you started from. A track that it has too stays as you drew it. Without it every track may be drawn anew, but a locked one.
- `--tolerance PS`: how far from its strobe a bit may arrive, and an address from its clock: one limit for both, and both are brought to within half of it where there is ground. Without it a bit may be 10 ps off and an address 25, and an address is brought no nearer than that.
- `--clearance MM`: the Default net class's clearance, on a board that keeps [its own rules](configuration.md#the-boards-own-rules---escalation-board), whose distance from holes the bends then keep too. Without it the project's is taken, which a routing step that narrowed one net has written down for all of the class.

By itself it grades nothing, so run [`check_connected.py`](utilities.md#connectivity-checker-check_connectedpy) and [`check_drc.py`](utilities.md#drc-checker-check_drcpy) on what it wrote. The autorouter does, and keeps the board as it was where a net more is open or there is one violation more of any kind.

### Try it

On an example board of this repository, a minute in all: the memory is routed, then its nets are matched.

```bash
python3 -X utf8 py_router/route.py kicad_files/orangecrab_ext_pll.kicad_pcb ram.kicad_pcb --nets "RAM_*" \
    --clearance 0.1 --track-width 0.1 --via-size 0.35 --via-drill 0.2 --grid-step 0.05
python3 -X utf8 py_router/match_lengths.py ram.kicad_pcb matched.kicad_pcb --given kicad_files/orangecrab_ext_pll.kicad_pcb
```

## What it does

- **It makes short nets longer.** A net is drawn in bumps where it runs straight and the ground beside it is free. No net is made shorter, and no via comes or goes.
- **Nets of the same memory step aside for one that lacks ground,** and no others. Where the first drawing leaves nets of a memory outside their limits, the ground is shared out to all of them and they are drawn once more: the tracks beside a straight stretch of a net that lacks ground go round the place its bumps need, and each takes along the ground that its own bumps need, so that one side of a bundle moves out into what lies empty beyond it. From one such place to the next they run straight across, if nothing stands there. The second drawing is kept only where it leaves less and no byte, and not the addresses, come out worse. A pair, a strobe, a clock, a track of your board and a locked one never move, and nobody arrives later for it than the last of his group did.
- **The strobe and the clock lead.** Where bits take longer than their strobe, the strobe is made longer first, before any other net takes the ground beside it, as far as its bits can follow. Then they are drawn out to it. A net three times as late as is usual in its group is named, and nobody is drawn out to it. One laid as a pair has been [drawn out as far as its group needs at least](differential-pairs.md#a-memorys-strobe-or-clock) by the pair step already, when the ground beside it was still free.
- **The farthest net counts most,** for it decides how fast the memory can run. Where not all can come to the strobe, all are first brought to where the last of them can come, and then on.
- **Where:** on the outer layers first. A bump reaches 1 mm from the track, 2 mm where that is not enough. Its arms stand three tracks' widths apart, closer only where another net needs the ground. Once all are drawn, those that stand closer than they need by then are drawn anew with wider arms: the same delay on less track. Tracks run at 0, 45 and 90 degrees only, and keep the board's clearances, that from another net's hole as the project states it now among them.
- **A pair stays a pair:** both tracks take the same meander, at the gap they have.
- **Two memories on the same lines** are matched one after the other, the one that the lines come to first before the other one: on the way to the second only what comes after the first is drawn out.
- **It asks before it draws:** each new track is asked of the same rules that the route step obeys, and none may part a pour from a pad of its net. Where KiCad is installed its own fill has the last word: a net it finds open now and did not before gives back the meanders that lie on the layers of its pours.
- **What is drawn stays:** the nets matched, and those that got a part of what they lack, are recorded in the project as protected, and no later step rips them.

## The two lines of a pair

One half of a signal that arrives before the other is noise. The step that lays a pair lays its two lines side by side; but they turn corners, they end at two pads, and one line may have to go round something, so they end up some tenths of a millimetre apart, now and then many. This step draws the shorter one out.

- **Which pairs.** Those that are fast by what they are called: by the names of their nets (`/PCIE_TX0_P`), by the functions of the pins they go to (`PERp0`), or by a connector made for one link (HDMI, SATA). `list_nets.py --diff-pairs` prints it beside each pair. USB 2, CAN, RS-485, sound and the two inputs of an amplifier do without. **To have such a pair evened out as well,** give it a skew rule in the board's custom rules, or record what its datasheet asks for (below); that number goes before the name's:

  ```
  (rule "usb" (condition "A.inDiffPair('/USB_D')") (constraint skew (max 0.5mm) (within_diff_pairs)))
  ```

- **From end to end.** A pair that runs on through capacitors or resistors in series is one pair: what the one half lacks, the other may give. A pair that `route_diff.py` matched itself (`--diff-pair-intra-match`, `--ac-couple-match`) is held to what it recorded there.
- **By which measure.** Where a rule, the pair step or a datasheet says how many millimetres, it is KiCad's number. For all others a millimetre counts by the time it takes on its layer. Where both lines run on the same layers that is the same thing. The two lines of a memory's strobe or clock are made equal before anything is matched to them, but not before the two together are as long as their group asks: that takes the ground on both sides of them, and the bumps of one line alone would stand in it. Where they run on different layers, or were more than 10 ps apart, they are brought to within 5 ps by the time their signal takes, as the rest of their group is.
- **Where the bumps stand:** where the two lines run apart anyway, mostly at their ends; only what finds no room there goes beside the stretch that they share, to the side away from the partner.
- **What it names and does not mend:** a line that took a long way round (`A LONG WAY ROUND`: it runs 41 mm where its partner takes 19), and a pair whose lines run beside each other for less than half of their way and more than 10 mm apart, on two layers perhaps (`NOT SIDE BY SIDE`). They arrive together all the same, but a pair of that kind has lost what it is a pair for: route it again.

```
  Pairs: 8 whose two lines are to be equally long (8 Ethernet), 8 of them farther apart than they may be, the farthest 9.43 mm; now 0
    A LONG WAY ROUND, for the route to mend: /Connectors/EthIN_45_N 25.7 mm where its partner takes 16.9, /Connectors/EthIN_78_N 20.7 mm where its partner takes 13.6
```

## The lanes of a link

A MIPI camera or display, an HDMI or DVI port and an LVDS display send their data over one to four pairs beside a clock pair, and the receiver reads every lane by that clock. So the lanes have to arrive with it, as a byte has to with its strobe. For MIPI's D-PHY AMD allows a lane 50 ps from its clock at 1.5 Gb/s, 30 at 2.5 and 17 at 4.5 ([UG863](https://docs.amd.com/r/en-US/ug863-versal-pcb-design/MIPI-D-PHY) v1.12, 0.075 of a bit); a millimetre of track takes 6 to 7 ps.

- **Which links:** those whose pairs are called alike but for the lane (`/CSI0_D0_P`, `/CSI0_D1_P`, `/CSI0_CLK_P`) and go to the same parts as their clock pair. Where the skill has [recorded](#what-a-datasheet-asks-for) the lanes, the record counts and not the names. PCIe, USB 3, SATA and DisplayPort have no such clock: each lane finds its own beat, and only its two lines are matched.
- **How near:** each lane within 10 ps of the clock, and within 5 where there is ground, both its lines in one meander. **HDMI and DVI** allow far more: the pairs may leave the transmitter a fifth of a character apart ([TI's HDMI Design Guide](https://e2e.ti.com/cfs-file/__key/telligent-evolution-components-attachments/00-138-01-00-00-10-65-80/Texas-Instruments-HDMI-Design-Guide.pdf): 888 ps at 225 MHz), which is 333 ps at the 600 MHz of HDMI 2.0. Only a lane more than 50 ps from the clock is brought nearer, to within 25 where there is ground. The clock is made longer first where most lanes take longer.
- **Not a clock that is one line:** SD cards, flash memories, Ethernet's RGMII or a parallel camera are left as they are, unless a datasheet's record asks for it. Designers leave them too: on 643 finished boards all lanes lie within 2 mm of one another on 16 of 132 such buses, but on 55 of 78 links of pairs.

The step that lays the pairs has the link in mind [as well](differential-pairs.md#a-memorys-strobe-or-clock): a lane that goes a long way round to save two vias has all others drawn out to it, so it asks for each such lane once more with its vias as much cheaper.

```
  Group CSI0 (MIPI): 10 net(s), 6 of them more than 10 ps from their clock, the farthest 26 ps; now 0, the farthest 4 ps
```

## What a datasheet asks for

A name tells that a link is fast, not how equal its lines have to be. The skill [`/find-high-speed-nets`](claude-skills.md#find-high-speed-nets) reads that in the datasheets of the parts and records it on the board; this step reads the record, wherever it runs. You can write one yourself:

```python
import sys
sys.path.insert(0, 'py_router')
from fast_nets import save_length_groups

save_length_groups('board.kicad_pcb', {
    'MIPI camera': {'nets': ['/CSI_CLK_P', '/CSI_CLK_N', '/CSI_D0_P', '/CSI_D0_N'], 'tolerance_mm': 0.15, 'within_pairs': True, 'why': 'its datasheet, page 31'},
    'RGMII receive': {'nets': ['/RXC', '/RXD0', '/RXD1', '/RXD2', '/RXD3', '/RX_CTL'], 'tolerance_ps': 50, 'by': ['/RXC']},
})
```

| Field | Meaning |
|---|---|
| `nets` | the nets, by name. Two nets are a pair whatever they are called |
| `tolerance_mm` or `tolerance_ps` | how far apart they may be: one of the two |
| `within_pairs` | true: that holds for the two lines of each pair among them. Without it every net is held to the others: in millimetres to the longest of them |
| `by` | the clock or strobe that the others are read by: each comes within the tolerance of that (in picoseconds; between the two parts that most of the nets go to) |
| `why` | where it is written, for whoever reads the record |

A call replaces what was recorded before. It says what is wrong, and records nothing, where a net is not on the board or a group does not say what it allows. The record lies with the board's other records, in its project and in the board file, and goes with every later step's output. It is no rule: KiCad does not grade it.

## How long a signal takes

| Counted | How |
|---|---|
| a track | its length at the speed of its layer: slower on an inner layer than on an outer one (6.9 against some 5.9 ps/mm in FR4), by the board's stackup, the track's width and the solder mask |
| a via | the way through its barrel. What its pads add is not known without a 3-D solver and is not counted: 20 ps at most, says Micron's TN-41-13 (page 11), and alike for nets with as many vias |
| the way inside the two chips | where the board gives it (`die_delay`, or `die_length`) |
| a meander's own arms | they take from each other's delay. In a short meander 0.1 mm over its plane, arms one track's width apart lose a quarter of it, three widths apart a sixteenth; in a long meander more, at one width up to 36 %, and 0.2 mm over the plane up to 52 % |
| the partner in a pair | on an outer layer a pair is 2 to 5 % faster than a track alone |

[The impedance page](api-impedance.md#propagation-delay) has the formulas and what they were held against. **KiCad counts the last two not at all,** so its net inspector shows a net in close meanders as longer than the time it takes.

## What that is good for

Each line of the step says at which speeds the farthest net of a group is within published limits. They are those of AMD's *Zynq-7000 PCB Design Guide* (UG933 v1.12, 27 September 2016) for its memory controller; other makers' guides ask for the like, and yours is the one that counts.

| | bits to strobe | addresses to clock |
|---|---|---|
| DDR3, DDR3L and LPDDR2 at their top speed (table 5-9) | 10 ps | 10 ps |
| DDR2 | 20 ps | 25 ps |
| DDR3 at 1333 Mb/s, memory rated 1600 / 1866 / 2133 (tables A-1 to A-4) | 15 / 56 / 69 ps | 30 / 50 / 60 ps |
| DDR3 at 1066 Mb/s, memory rated 1333 / 1600 / 1866 / 2133 | 45 / 50 / 91 / 104 ps | 83 / 103 / 123 / 133 ps |
| DDR3 at 800 Mb/s, memory rated 1066 / 1333 / 1600 / 1866 | 72 / 107 / 113 / 150 ps | 85 / 150 / 150 / 150 ps |
| DDR4 on AMD's Versal (*Versal PCB Design Guide* UG863 v1.12, 16 June 2026, "Timing Constraint Rules") | 100 ps | 8 ps to a DIMM |
| LPDDR4 and LPDDR4X on it | 100 ps | 100 ps, `CKE` and `CS` 20 ps |
| DDR5 on it | 50 ps | 50 ps |
| LPDDR5 on it | 50 ps from `WCK` | 50 ps, `CS` 20 ps |

(The DDR3 rows: for a controller at its own top speed; the lower of DDR3 and DDR3L.) UG933 wants the clock's way no shorter than a strobe's, for write leveling; UG863 lets the clock of a DDR4, LPDDR4 or DDR5 come 149 ps before a strobe. The step says where it comes earlier, and changes nothing for it.

**Which kind of memory it is** the step reads off the names of the nets: in so many letters (`DDR3_`, `/LPDDR4/`), or by a net that only one kind has (`BG0` and `ACT` a DDR4, `WCK` an LPDDR5, commands over `CA0` and on an LPDDR4 or a DDR5). A DDR2 and a DDR3 have the same nets, and other memories are drawn with their names: where nothing tells them apart the step says that it does not know, and by a DDR3's limits what they would be good for "were it a DDR3". The nets are brought as near to their strobe on any of them.

### Why an address may be later than a bit

A bit is read twice a clock, an address once, so it has twice the time. The guides give it more: AMD 30 ps against 15 for a DDR3 at 1333 Mb/s with a memory rated 1600 (the table above), [Microchip](https://onlinedocs.microchip.com/oxy/GUID-FF8061A7-7A15-470F-A6F5-E733C24D85F0-en-US-11/GUID-F644A442-EEC8-417D-9325-2349FBFCBD11.html) 100 ps against 25 for a DDR4. And designers do the same. On 28 finished boards half of all bits arrive within 4 ps of their strobe, and half of all addresses within 22 ps of the clock.

So a bit is brought as near to its strobe as the ground allows, and an address to within 25 ps of the clock and no nearer: what it would get beyond that is only track, and ground that a bit may need. Where one cannot come so near without another one falling out of its 25 ps, it may stay up to 50 ps off, and no track steps aside for it. Every address beyond 25 ps is named all the same.

A memory that reads its addresses twice a clock as well (LPDDR2, LPDDR3, LPDDR5) has them held to 10 ps, like its bits.

## Is the memory routed as it should be?

The run says so at the end, in one line where all is good and with a line for each byte and each group that is not:

```
DDR memory: SUCCESS, each byte on one layer with its strobe, every net in time (bits within 10 ps, addresses within 25: good for a DDR3 at 1333 Mb/s with a memory rated 1600, AMD UG933)
```

```
DDR memory: WARNING, 2 of 2 bytes not on one layer, 13 of 49 nets out of time, the clock before a strobe
  LAYERS byte_lane_0, U3 to U4: 6 layers, its strobe RAM_LDQS+ on In1.Cu (2 vias) and RAM_LDQS- on In3.Cu then In1.Cu (3 vias), 1 of the 9 other nets on In1.Cu; RAM_D1 on B.Cu (2 vias); ...
  TIMING byte_lane_0, U3 to U4: 2 of 11 nets more than 10 ps from the strobe, the farthest 33 ps (140 before their lengths were matched): were it a DDR3, good at 1333 Mb/s with a memory rated 1866, 1066 Mb/s with a memory rated 1333, 800 Mb/s with a memory rated 1066 (AMD UG933); beyond the 10 ps: RAM_D4 23 ps (3.3 mm) too late, RAM_D1 21 ps (3.5 mm) too early
  ...
```

**A byte on one layer.** The strobe says when to read the bits, so whatever delays the one should delay the others as much. On one layer they run at one speed, beside one plane, and through vias alike: how much a via delays a signal depends on the layers it begins and ends on, by up to 20 ps, and only of vias that are all the same can that be ignored (Micron TN-41-13, page 11). AMD asks for it: "DQ and DQS signals in the same byte group should be routed on the same layer" (*Versal PCB Design Guide* UG863 v1.12, 16 June 2026). So a bit on another layer than its strobe, and one that changes its layer on the way, is a warning, named with its layers in turn and its vias. The short piece between a ball and its via is no layer of its own, up to a sixth of a signal's edge (2.5 mm). It is advice and not a rule: with two layers, or many memories on few, it cannot always be had. [The bus step](bus-routing.md) leads a byte on one layer at a price, where its lanes have three or more, and says what came of it. Addresses and commands are no byte: their layers are told and nothing is warned of.

**A timing violation** is a bit that arrives more than 10 ps from its strobe, or an address more than 25 ps from the clock. Within that a DDR3 is good for its top speed with a memory rated one speed faster. Other memories have limits of their own, and the line says them. The line says which slower speeds allow for the farthest one ([the table](#what-that-is-good-for)). A clock that arrives more than 10 ps before a strobe is one as well.

| Where | What says it |
|---|---|
| `autoroute.py`, also with `--finish` | its last lines, of the board it ships; `memory` in its summary |
| the plugin's **Auto > Autorouter** tab | the text under the steps, at the end |
| `match_lengths.py` | its last lines |
| any board, whoever routed it | [`check_memory.py`](utilities.md#ddr-memory-check-check_memorypy), which changes nothing |

A board without a DDR hears nothing of it.

## What you get

A line for each group and one for all (of the board in the picture):

```
  DDR group command_address, U3 to U4: 27 net(s), 22 of them more than 25 ps from their clock, the farthest 132 ps; now 11, the farthest 110 ps: were it a DDR3, good at 1066 Mb/s with a memory rated 1866, 800 Mb/s with a memory rated 1333 (AMD UG933); 4 on F.Cu, 3 on In2.Cu, 2 on In1.Cu, 2 on In4.Cu, 16 from layer to layer; no more ground for the clock: RAM_D12 and RAM_D14 beside it; RAM_A4 66 ps (11.3 mm) too early (GND and /sheetHyperRAM/RAM_VDD beside it), RAM_A8 58 ps (9.9 mm) too early (RAM_A11 and RAM_A9 beside it), RAM_A2 5 ps (0.7 mm) too late, RAM_BA2 8 ps (1.2 mm) too late, RAM_A3 10 ps (1.4 mm) too late, RAM_CS# 13 ps (1.8 mm) too late, RAM_A10 22 ps (3.3 mm) too late, RAM_RAS# 26 ps (3.6 mm) too late, RAM_CAS# 29 ps (5.0 mm) too late, RAM_BA0 38 ps (5.5 mm) too late, RAM_ODT 85 ps (12.1 mm) too late
    The clock arrives 84 ps before a strobe: AMD UG933 (table 5-9) wants its way no shorter than a strobe's, for write leveling
  DDR group byte_lane_0, U3 to U4: 11 net(s), 10 of them more than 10 ps from their strobe, the farthest 140 ps; now 2, the farthest 33 ps: were it a DDR3, good at 1333 Mb/s with a memory rated 1866, 1066 Mb/s with a memory rated 1333, 800 Mb/s with a memory rated 1066 (AMD UG933); 2 on In1.Cu, 2 on In2.Cu, 2 on In4.Cu, 1 on B.Cu, 1 on F.Cu, 1 on In3.Cu, 2 from layer to layer; RAM_D1 21 ps (3.5 mm) too early (RAM_D10 and RAM_UDQS+ beside it), RAM_D4 23 ps (3.3 mm) too late
  DDR group byte_lane_1, U3 to U4: 11 net(s), 9 of them more than 10 ps from their strobe, the farthest 85 ps; now 0, the farthest 4 ps: were it a DDR3, good at its top speed (AMD UG933); 2 on B.Cu, 2 on In4.Cu, 1 on In1.Cu, 1 on In2.Cu, 5 from layer to layer
  Lengths matched: 41 net(s) out of their group's limits, 13 now; 349 bump(s) on 34 net(s), 462.2 mm more track
```

Nine addresses of this board stay too late for its clock. One of the clock's two tracks runs straight for 3 mm in all and has used what a meander there gives, and a pair can go no further than the poorer of its tracks: that is for the route to mend, not for a meander.

Every net that stays outside its limits is named, with how much and what stands beside it: "too early" by so many picoseconds beyond what it is allowed. A strobe or a clock that has gone astray, and not its nets, is named as a fault of the routing. The autorouter says both again in its last lines, and in its summary (`memory`, `memory_timing`, `lengths_left`; of the pairs `pairs_left`, `round_ways` and `not_side_by_side`). In `JSON_SUMMARY`, the last line of `match_lengths.py`, a group (`groups`) has

| Field | Meaning |
|---|---|
| `nets`, `open` | how many it has, and how many of them no track joins yet |
| `unit`, `window` | `ps` for a memory, `mm` for a rule; from when to when, or from how long to how long |
| `apart`, `worst` | how many nets are outside their limits, and how far from its strobe or clock the farthest arrives (of a rule: how far out of it), before and now |
| `lead` | the strobe or clock: its `nets`, when it arrives before and now (`ps`), and of a clock how much after the latest strobe (`after_strobes_ps`). Where a net is too late for it, the last four fields of a net (below) as well: of a pair, those of the track that has less left |
| `good_for` | the speeds of a DDR3 that allow for `worst`, each with the slowest memory that does, Mb/s |
| `memory` | the kind of memory as the nets' names say it (`DDR3`, `LPDDR4`, ...), or empty |
| `layers` | of a memory's group: the `one` layer that all its nets run on, or null; the layer of its strobe or clock (`lead`); of each of its `nets` the layers in turn and how many vias it takes |
| `aside` | who stepped aside in the end, and how far (mm) from where they lay: {the net it was for: {net: mm}} |
| `arms` | the nets whose meanders' own arms take more than four times the limit from their delay, and how many ps. That is worked out to about a tenth, at worst to a quarter of it, and there a quarter is the limit itself: where the memory is to run at its full speed, give these more ground, or have a field solver time them |
| `fault` | where the lead has gone astray: how much after the middle one of its nets it arrives, in `ps` and in `mm` of track, and how many of them are `together` |
| `left` | each net outside its limits, with the fields below |

| Field of a net | Meaning |
|---|---|
| `mm`, `ps` | how much too short or early (below 0), too long or late it is now |
| `given_mm` | how much longer the step has made it |
| `straight_mm` | how much of it ran straight before, where a meander could stand. In a memory's group only its way between the two chips counts, not a stub to a resistor, and on the way to a second memory what comes after the first |
| `gives_mm` | what meanders there could give it in all, their arms as close as they go, those it has now among them: `as_it_stands`, `without_lanes` (were the other nets to be matched away) and `without_tracks` (were all other nets' tracks away) |
| `in_the_way` | what takes the ground beside it, the most first: `net`, `what` (`lane`, `track`, `via`, `pad` or `area`) and `mm2` |

and a pair (`pairs`)

| Field | Meaning |
|---|---|
| `name`, `why`, `asked` | its two lines; the link it is by name, or the rule or the record that holds it, and then `asked` is true |
| `by`, `limit`, `apart` | how its lines are compared (`length`: KiCad's millimetres, `time`: millimetres by the time they take, `signal`: a memory's strobe that its group brings together); how many mm apart they may be, and are, before and now |
| `mm`, `ps_per_mm` | the length of each line as KiCad counts it, before and now; what a mm of them takes |
| `left` | where it is still too far apart: the short line (`net`), and the fields of a net (above) from `given_mm` on |
| `round` | the line that took a long way round: `net`, its `mm`, and those of its partner (`partner_mm`) |
| `beside`, `alone` | for how many mm the two ran beside each other when the step began, and how long the shorter of them was; true where that is hardly a pair |
| `layers` | where the two ran on different layers for more than 2 mm: for each layer how many mm the first line ran there more than the second |

## What it does not do

- **It moves no via, no pad, no pair and no other net to make room.** Where those stand beside a net, or where the nets of the memory fill all the ground there is, it stays short, and is named (`without_lanes` below `gives_mm` tells what it could get were they gone). Give the memory more room, or another layer, and route again.
- **It does not shorten a net that is too long.** One that took a long way round is a matter of the routing, not of meanders. The [bus step](bus-routing.md) prefers ways on which the others of its group can still follow.
- **It leaves a rule in picoseconds alone.** KiCad times such a net by its class's tuning profile; [`--time-matching`](length-matching.md#time-matching) of the route step matches by that.
- **It is not the route step's `--length-match-group`,** which draws meanders [while it routes](length-matching.md), for the groups you name, with the nets that come later not yet laid.
