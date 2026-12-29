# Current-Sense Lines

A chip measures a current by the voltage over a resistor of a few milliohms, a shunt. A copper track has half a milliohm for each square of it. So a line to the chip that leaves the net a few squares away from the resistor reads the load's track too, and the chip sees more current than flows: a charger stops too early, a motor driver trips. No checker finds that. The net is connected and no distance is broken.

Designers take the two lines from the resistor's own pads, lay them side by side, so that what one picks up the other does too, and let the load join at the pad. Every route step does that by itself, with no flag, from the command line and in the plugin.

On 27 boards, the whole chain, beside the same boards as their designers routed them:

| | before | now | designers |
|---|---|---|---|
| lines by which the chip reads more than a tenth too much | 19 of 54 | 0 of 54 | 2 of 53 |
| pairs of 3 mm and more that run side by side over 80 % of their way | 9 of 28 | 19 of 28 | 16 of 29 |
| the way of the load's own current to the resistors, all added up | 1319 mOhm | 163 mOhm | 132 mOhm |

## Which lines they are

[The board's record](circuit-record.md) says it, kind `sensing`: an agent has found out which pins of a chip read, and over what ([`/analyze-power-nets`](claude-skills.md#analyze-power-nets), Step 9). Where nothing is recorded, as when `autoroute.py` runs by itself, the circuit says it:

- **A resistor of 0.2 ohm and less**, by its value (`R010`, `5m`, `0.3mR`, `.05`), with two pins of one chip beside one another on its two ends, straight or behind one filter resistor in each line. Of several pins, the two whose names differ by their sign alone (`IN+` and `IN-`, `SRP` and `SRN`). Two supply pins read nothing, nor does a pin that the chip has twice on the net: that one carries the current.
- **With ground at one end**, one pin of a chip on the other end's net, beside what the current comes from.
- **Net ties**: two nets that each begin at a tie to a supply, to ground or to such a resistor, or at the resistor's own pads for it, and lead to two such pins. A tie between two signals is a jumper.

The step names each with what it laid:

```
  R9 at U3.1, 2: R9.1 to U3.1 8.9 mm, 2 via(s); R9.2 to U3.2 9.1 mm, 2 via(s), 97 % side by side
```

`no way from R9.1 to U3.1` means that the route step laid that line like any other net's; look at it. All of it stands in `JSON_SUMMARY.sensing_lines` too.

## How they are laid

1. **Before the [plan of all nets](planning-together.md)**, after the fan-out, whose stub at the chip a line joins. Nothing else has taken the ground yet.
2. **Each from the resistor's pad**: for the search a line is a net of its own, and the rest of its net is foreign to it. It is as wide as the run's tracks, whatever the net is asked for.
3. **The one drawn to the other.** The first is laid, the second beside it, and the first once more beside the second: in both orders, and once with the first drawn to the middle between the two. The best counts track, vias at the run's price, and three times the length on which the two are more than a millimetre apart. The first leaves the second room at its pads. Two lines without a way are asked for once more on a grid twice as fine. Where they cannot lie side by side, each still leaves from its own pad.
4. **Held.** A KiCad group `sense:<REF>.<PAD>` holds the tracks and vias of each line ([Kelvin sense branches](configuration.md#kelvin-sense-branches-board-declared-no-option)). The net's other copper joins at the resistor's pad alone, in this step and in every later one: pours, areas for supplies and patches at converters go round the line. To let a line go, ungroup it in KiCad.

**The load's own way** gets a supply's width: the nets at the two ends of the resistor carry the current that is read there, whatever they are called ([What a net is](utilities.md#what-a-net-is-a-ground-a-supply-a-reference)), unless one of them has nothing on it but the pins that read.

**An open net is never the price.** Where a net stays open after every pass of the step, it is asked for once more together with the routes in its way, and then with these lines free to move too. A line that gives way is laid again as what it is, from the resistor to the chip, and held where it then lies.

## Where to look

- `py_router/sense_lines.py`: which lines (`sensing`), how they are laid (`lay`), the groups in the file (`declare`).
- `py_router/sense_branch.py`: what a group means to every step.
- Tests: `tests/test_sense_lines.py`, `tests/gui_parity/test_sense_lines_gui.py`.
