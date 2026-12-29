# Crystals, Antennas and Quiet Ground

Some parts are hurt by what runs past them, and nothing on the board says so: no rule is broken by a chip select under a crystal, and no checker sees that an antenna stands over ground. What a designer does there by habit, the routing steps do by themselves, with no flag.

Which parts these are is told by [the board's record](circuit-record.md): an agent finds out from the circuit and the datasheets what the crystals and antennas are, and writes it down. Where nothing is recorded, as when `autoroute.py` runs by itself, the steps go by what the board file says. A crystal is told by a word and by its circuit together: its library's name, its value or its reference, and two lines and else nothing but ground, or a ground, a supply and one to three lines for an oscillator. The autorouter's log says what it took by the board's words alone.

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
- So are resistors, capacitors and beads: a track between the pads of one is often the only way, and designers use it.
