# What the Parts Are, on Record

A designer knows that the short net between `L1` and `C7` feeds the antenna, that `X2` is the crystal and that the pad under `Q3` gets hot. The board file seldom says so. Names give hints, and hints fail both ways: an antenna can hang on `Net-(C7-Pad1)`, and `D_SMA` is a diode.

So an agent finds it out, from the circuit and the datasheets, and records it on the board. The skills [`/plan-pcb-routing`](claude-skills.md#plan-pcb-routing), [`/find-high-speed-nets`](claude-skills.md#find-high-speed-nets), [`/analyze-power-nets`](claude-skills.md#analyze-power-nets) and, for the kind `pair`, [`/identify-diff-pairs`](claude-skills.md#identify-diff-pairs) do that. Every step then asks the record first, and asks no name of a kind that is on record. Where nothing is recorded, as when `autoroute.py` runs by itself, a step goes by what the board file says: a net class, a pin's type, a reference, a library's name, the circuit.

## The kinds

| Kind | What it is | A row must have | It may have |
|---|---|---|---|
| `antenna` | what sends or receives, and the line to it | one of `part`, `area`, `nets` | `chip`, `pins`, `series`, `ohms`, `mhz` |
| `crystal` | a crystal, a resonator or an oscillator, and its lines | `part`, `nets` | `chip`, `pins`, `mhz` |
| `switch_node` | the net between a converter's switch and its coil | `net`, `chip`, `coil` | `parts`: the others on it that carry the coil's current |
| `input_loop` | a converter's supply pins and the capacitor that feeds them; of one that steps up, the pad that gives its pulses on (the diode's, or the chip's output pin) and the capacitor there | `chip`, `pins`, `cap` | `ground_pins` |
| `feedback` | the net by which a converter senses its output | `net`, `chip` | `pins`, `senses` |
| `power_output` | the output of a power stage: a motor's phase, a loudspeaker's line, a heater | `nets` | `chip`, `parts` |
| `hot_pad` | a pad that leads heat out of its part | `part`, `pad` | `heat`: what makes it hot |
| `supply_line` | a net a supply comes in by, in front of its fuse, switch or filter | `nets` | `parts` |
| `sensing` | the lines by which a chip [reads a current](current-sense-lines.md) over a resistor, or a voltage at a far place over net ties | `chip`, `pins`: the one or two that read, and one of `part`: the resistor, `nets`: the two lines from the ties | `series`: the filter resistors in the lines, `ohms` |
| `sensitive_input` | a line whose few millivolts or nanoamperes count | `nets` | `chip`, `pins`, `parts` |
| `fast_line` | a single line with steep edges | `nets`, and one of `mhz`, `rise_ns` | `chip` |
| `barrier` | a part that isolates: an optocoupler, a digital isolator, a transformer, a relay, a mains entry | `part`, `sides`: a list of its pads for each side | `mm`: the distance to keep between the sides |
| `domain` | what stands on one side of the barriers | `ground`: the net it is poured with, or `none` (mains, a relay's contacts), and one of `nets`, `parts`: as many as it takes to tell it | |
| `high_voltage` | a net whose voltage asks for more distance than the clearance | `nets`, `volts`: the highest they have against the nets beside them | `mm`: the distance they ask for |
| `pair` | the two lines of a differential pair | `nets`: two, in this order: the positive line, the other | `chip`, `pins`, `ohms` |

Every row says `why`: what tells it, and where that is written.

- A part is named by its reference, a net by its full name.
- `pins`, `ground_pins`, `pad` and `sides` are pad numbers of the row's `chip` or `part`. `senses` names pads of any part, as `U3.7`.
- `nets` of an antenna are the whole line from the chip's pin to the antenna, in that order, and `series` the parts between them. A module with an antenna of its own has no such line: name the module as the `part`.
- `volts` is what a net has against the nets beside it, the peak of an alternating voltage. The chain [gives such a net a class](power-nets.md#a-high-voltage) that keeps it off all others. What a switch, a relay or a triac leads the voltage on to it finds by itself; a net that it would take for one of these and that is none goes on record with its own `volts`.
- With rows of the kind `pair` on record, exactly those are the board's differential pairs, whatever the nets are called ([what tells a pair](differential-pairs.md#identifying-differential-pairs)).
- `area` is a list of corners `[x, y]` in mm: the ground the thing takes, where its part does not show it (one end of a module, a drawing without a part).

## Record it

```python
from circuit_record import save_circuit
save_circuit('board.kicad_pcb', {
    'antenna': [{'part': 'AE1', 'nets': ['Net-(U4-LNA_IN)', 'Net-(AE1-FEED)'],
                 'chip': 'U4', 'pins': ['1'], 'series': ['L1'], 'ohms': 50, 'mhz': 2440,
                 'why': "the radio's pin LNA_IN over the filter C7, L1, C8 to the chip antenna (datasheet, page 31)"}],
    'crystal': {'none': 'the module has its own'},
    'hot_pad': {'not known': 'no datasheet of U5 found'},
}, by='find-high-speed-nets')
```

- **A kind is recorded whole**: all of it there is on the board. It replaces what was recorded of that kind; a kind you do not name stays as it is, and `None` takes one back.
- **`{'none': why}`** says that you looked and the board has none. No step looks for one by its names then.
- **`{'not known': why}`** says that you looked and could not tell. The steps go by what the board file says, as without a record.
- A kind, a part, a net or a pad that does not exist, or a row without a `why`, is refused with every reason at once, and nothing is recorded.

It goes into the project beside the board (`circuit` in the `.kicad_pro`'s `kicad_routing_tools`), which every later step's output carries. Record it on the board that the chain starts from.

In KiCad the plugin records it on the open board: a routing plan from the AI tab begins with a step that does, and the Planes tab's **Ask AI** button records what `/find-high-speed-nets` found.

`barrier` and `domain` are read by every step that pours: [a pour stays on its side of a barrier](route-plane.md#a-pour-stays-on-its-side-of-a-barrier). The highest frequency of a `fast_line` (its `mhz`, or 350 MHz over its `rise_ns`) says [how far the ground may be from a tie](route-plane.md#the-ground-of-the-layers-tied).

Three things keep records of their own: the roles of the parts in the power tree and the current of each net ([Power Net Analysis](power-nets.md)), [how equally long the lines of a link have to be](matched-lengths.md#what-a-datasheet-asks-for), and [which parts are a card's edge](configuration.md#edge-connector-fingers).

## Read it

```python
from circuit_record import on_record
found = on_record(pcb, 'hot_pad')     # None: go by the board itself; [] : none on this board; else the rows
```

The steps that lay a converter's copper, the copper round hot tabs and the vias under hot pads ask through `converters.py` (`nodes`, `inputs`, `hot_pads`), which puts the record before what the circuit says.

What comes back is a list of the rows, with `found.by`, who said so, and `found.none`, why the board has none. `found.said(lambda row: row['part'])` puts it in a line for a log: who says what, or that it is told by the board alone. `not_known(pcb)` names the kinds that an agent looked for and could not tell.
