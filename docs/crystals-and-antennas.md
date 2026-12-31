# Crystals, Antennas and Quiet Ground

Some parts are hurt by what runs past them, and nothing on the board says so: no rule is broken by a chip select under a crystal, and no checker sees that an antenna stands over ground. What a designer does there by habit, the routing steps do by themselves, with no flag.

Which parts these are is told by [the board's record](circuit-record.md): an agent finds out from the circuit and the datasheets what the crystals and antennas are, and writes it down. Where nothing is recorded, as when `autoroute.py` runs by itself, the steps go by what the board file says. A crystal is told by a word and by its circuit together: its library's name, its value or its reference, and two lines and else nothing but ground, or a ground, a supply and one to three lines for an oscillator. The letter `X` alone is no such word: by the standards of references it is a terminal, a plug or a socket, and 33 of 50 such parts on 650 boards are one. An `X` is a crystal where its name or value says so, a frequency for instance, or its pins are an oscillator's (`V+`, `GND`, `OUT`, `EN`), or its two lines are called a crystal's (`XTAL1`, `OSC_IN`, `XTA`). The placement tools read it the same way. The autorouter's log says what it took by the board's words alone.

## Nothing foreign between the pads of a part that resonates or holds a field

The gap between the pads of a crystal is free ground to a router, and it used it: an SPI bus went through the crystal, a supply through the coil of the converter beside it. A track there takes up the clock or the field, and gives its own edges to them. Designers leave that ground alone. The figures are of 578 boards, routed and as their designers drew them: how many of these parts have another net's track between their pads, on their own side.

| | Parts | Ours, before | Designers |
|---|---|---|---|
| Crystals and oscillators | 335 | 24 % | 2 % |
| Coils | 965 | 20 % | 4 % |
| Filters | 47 | 21 % | 0 |
| Transformers | 32 | 25 % | 9 % |

So the ground between the pads of such a part, on the face it stands on, is closed to the tracks and vias of every net but its own and the ground's. The area is the outline of its pads and no more, so there is no distance to set. A net with a pad of its own in there keeps its way in.

It is a wish of the router and no rule of the board. A net that has no other way still goes through: the runs that finish what is open are not held to it, and no report names copper found there.

On 49 boards that had such crossings, all but one of the 54 are gone, but for the cans below. The price: 37 vias more on 5554, no net open, no track longer in sum.

- The layers below are left alone. Designers have as many tracks there as the router had: on 39 boards and on 42.
- An oscillator's can on more than two legs is left alone too. It is as wide as a chip, and 8 of 13 designers lead lines through between its legs.
- So are resistors, capacitors and beads: a track between the pads of one is often the only way, and designers use it. The parts that [a radio line](#how-wide-the-line-to-an-antenna-is) goes through are an exception: nothing foreign goes between their pads either.

## The lines of a crystal and of a radio come first

A crystal swings on a few picofarads, so its two lines want to be short, on one side of the board, without a via, and nothing should make them go round. The same holds for the line from a radio's pin through its matching parts to the antenna.

An oscillator, which has a supply of its own, drives its line, often all over the board: that one is a net like any other.

Most of these lines begin at a chip whose pins are led out before anything is routed, and that step decided their fate. It leads all lanes to a boundary round the chip, and a crystal stands inside that boundary. The two lanes ran past the crystal, and the router brought them back across one another: of 92 crystal lines that had a via where the designer needs none, 81 began at a chip with a fan-out.

So a fan-out (`qfn_fanout.py`, `bga_fanout.py`, the plugin's Fanout tab) now lays these lines before it leads out a pin: each line whole, on the chip's side, with no via. It keeps the ground straight ahead of the chip's other pins free for them. A line that has no such way, or only one much farther round, is left to the route step. That step holds the ground of the lines it finds unrouted before it looks for any other route ([how](planning-together.md#a-capacitor-and-its-pin)).

Many a chip with a crystal needs no fan-out, and only differential pairs come before the route step. A pair went between the crystal and its chip, and the crystal's lines dived under it. So on a board with pairs `autoroute.py`, and the plan of `/plan-pcb-routing`, ask such a chip's fan-out for these lines alone. The pair then goes round. The log names the lines:

```
  5 of 5 line(s) of a crystal or a radio laid before the pins are led out, on F.Cu and with no via: ...
```

## How wide the line to an antenna is

A radio line is made for an impedance, mostly 50 ohm, and its width follows from the board's stackup. The router drew it at the width of its signals, 0.1 mm, which is 100 ohm and more. On 91 boards with such a line the designers' width is 1.05 times what 50 ohm asks for, as the middle of all, on two, four and six layers alike.

`route.py` now asks that width for each net of such a line:

1. what is asked for that net by `--power-nets-widths` or by a [declared impedance](api-impedance.md) stays as it is;
2. else the width of its net class, where that is wider than the Default class;
3. else the width for its ohms: what the record says, or 50, over the next plane and with ground 0.2 mm beside it. The ground that the last step pours keeps that gap from the line.

The two lines of a balanced antenna are a [differential pair](differential-pairs.md), with a width of their own. A strip of many micro coaxes, a camera's or a display's, is no radio line.

It is drawn that wide up to its pads, and narrower only where there is no room: beside other copper, and in the gap to the other pads of a part, to which it comes no nearer than its own pad does, or than a track as wide as its narrowest pad has to. So it does not fill the gap under a small capacitor, nor the one between two pins. No net stays open for a width. The autorouter says at its end which lines have a neck that puts them 10 % and more off their ohms, which is what a fab promises to hold, and how long it is (`narrow_feeds` in `AUTOROUTE_SUMMARY`). A board of four layers and more that declares no stackup gives no width: there the line stays at the run's track.

## The ground of an antenna

An antenna works against the ground beside it and dies over it. The ground step poured the whole board, and with it the ground under chip antennas, under antennas drawn in copper and under the antenna end of radio modules, on every layer. No checker sees that.

So nothing of another net goes under an antenna, or between it and the board's edge, on any layer: no pour, and no track or via as long as it has another way (a wish, as above). The ground's own tracks and vias are no exception, unless the antenna has a pad of it. The pours keep a little more off: 2 mm on either side of it, and half a millimetre before it, where the ground it works against begins. These numbers are the designers'. Of 21 antennas none has copper of another net between it and the edge; half have ground within 0.6 mm before them; beside them it begins 1 to 2 mm off or not at all.

| What | How it is told | What is kept off |
|---|---|---|
| A chip antenna, an antenna drawn in copper | the record; else its reference (`AE1`, `ANT1`), the word in its name, or copper that a part draws far past its pads | pours, tracks and vias, on every layer |
| The antenna end of a radio module | the record; else a part of eight pads and more with a free end, whose name or description says radio (`Wi-Fi`, `ESP32-..`, `MDBT..`) | pours, on every layer. Tracks may go there: designers lead as many through as the router does |
| A patch antenna, fed from below its middle | a body of 10 mm and more with its pins inside | tracks on its own face. It stands on ground and needs it, and a via may come up through that ground |
| A coaxial socket, the pad for a wire | | nothing |

Where the board has a rule area over the antenna, most often in its footprint, that area says how far the pours keep off on its layers. A record with an `area`, the clear area of the part's datasheet, is taken as it is given, for pours and tracks.
