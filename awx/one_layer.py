"""one_layer.py -- A BYTE ON ONE LAYER, in the one search (one_search.Search).

The bits of a byte are read by its strobe, and a designer leads them all on one layer: at one speed, beside one plane, through vias alike (AMD UG863, "Required Memory Routing Guidelines", 2: "DQ and
DQS signals in the same byte group should be routed on the same layer"). The search took each lane where it was cheapest for itself, and a byte lay over four layers: those of its balls that stand by
the array's edge ran out on the pads' own layer, which takes no via, the others wherever there was room.

WHAT A TRACK OFF ITS BYTE'S LAYER COSTS. How late a via makes a signal hangs on the layers it begins and ends on: 20 ps at the most, and no more than that is known of it; only vias that are all the
same can be left out of account (Micron TN-41-13, page 11). A track on another layer has two vias that are not its fellows', so it may stand 40 ps off them, and no meander can draw it out by what
nobody knows. It pays what the search asks for as much time that a group lacks (one_matched): so many millimetres of a lane's own way. A price and no rule: a lane that saves more elsewhere goes there.
  A byte's layer is the one that most of its tracks run on, its strobe's two among them. A PLANE'S LAYER IS NO BYTE'S, ground's or a supply's: a lane or two run through a plane at a price (one_sides.
ways_on), ten side by side cut it in two beneath the memory. A track there is off its byte's layer like any other.

WHILE THE PLACES ARE LOOKED FOR IT COSTS MORE. A byte falls apart lane by lane, each going where that pays, but comes together only all at once: one alone that would go to its fellows finds strangers in
its way there, and the strangers have no reason to leave. And what sharing a place costs grows from round to round, and all else is lost beside it. So the byte is held together until all have places,
by the price of the dearest thing a lane does there: a dive with a via at both its ends, which gives it four. From then on a track pays its own price, and those go that save more than that. A field
found so has more of its tracks on their bytes' layers than one searched at that price from the first, and is the cheaper of the two by that very price.

WHERE IT IS NOT ASKED (bytes_of): where the lanes have fewer than three layers. Two bytes that lie side by side take one each, and what crosses them, the addresses, needs another. Asked with two, the
ends came in so all the same, and the lanes had to dive between them: as many tracks on one layer in the end as without, for a sixth more vias, and pads and a net that is no lane shut in."""
import collections
import contextlib
import io
import json
import os

import one_matched

#: (ps) What a via may make a signal later by, at the most (Micron TN-41-13, page 11)
VIA_PS = 20.0
#: How many layers the lanes have at the least where a byte is asked to run on one of them
LAYERS = 3


def bytes_of(x, ground=()):
    """[[leg]] the bytes of bus x, each with its strobe, a pair's legs a track each; none where the lanes have too few layers, those of solid `ground` left out"""
    return one_matched.groups_of(x, 'strobe') if len(set(x.layers) - set(ground)) >= LAYERS else []


def price_of(pace, step_mm):
    """what a track off its byte's layer costs, in vias; `pace` one_matched.Pace, `step_mm` what a mm of a lane's own way costs"""
    return 2 * VIA_PS / pace.fast * step_mm


def main_layers(its, planes=()):
    """({the layers most of a byte's tracks run on}, how many do) of `its` [({its layers}, its tracks)]: a lane that changes its layer on the way counts for none, nor one on a layer of `planes`"""
    n = collections.Counter()
    for on, tracks in its:
        if len(on) == 1 and not on & set(planes):
            n[min(on)] += tracks
    top = max(n.values(), default=0)
    return {L for L, m in n.items() if m == top}, top


def tracks_off(its, planes=()):
    """how many tracks of a byte do not run on the layer that most of them do, none of `planes`"""
    return sum(t for _on, t in its) - main_layers(its, planes)[1]


def stay(plan, names, bytes_):
    """{lane: [its byte's layer, what leaving it costs, in vias]} for the lanes' own solve, of the lanes that the search's ends of a bus (`plan`: their layers at both parts) gave their byte's layer.
    An end with a via stands on every layer, and the solve moved it to whichever suited the crossings: of eleven tracks that came in on one layer three stayed. One that the search led elsewhere pays
    nothing: it had its reason. `names` {lane: its net's name}, `bytes_` Layered.bytes_said"""
    return {k: [b['layer'], b['price']] for b in bytes_ for k in plan['nets'] if names.get(k) in b['nets'] and {plan['tooth_layer'][k], plan['dest_layer'][k]} == {b['layer']}}


def on_board(out, summaries, log):
    """ON WHICH LAYER EACH BYTE RUNS on the board OUT that a bus step hands on, where its ends were found with a price on that: [{'name', 'layer': the one that most of its tracks take between the two
    chips, 'on': how many do, 'tracks': of so many, 'layers': {the layers a track takes, in turn: how many do so}, 'cost': {layer: what all of it would have cost there as the ends stood, in vias}}],
    a line of LOG each. `summaries`: those of the step's groups (the field each was laid on, and beside it what the search said: Layered.bytes_said)"""
    cost = []
    for p in dict.fromkeys(filter(None, summaries)):
        try:
            with open(p, encoding='utf-8') as f, open(os.path.join(os.path.dirname(json.load(f).get('field') or ''), 'group.json'), encoding='utf-8') as g:
                cost += [(set(b['nets']), b['cost']) for b in json.load(g).get('bytes') or ()]
        except (OSError, ValueError):
            continue
    if not cost:
        return []
    import memory_report
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()):
        groups = memory_report.read(parse_kicad_pcb(out), out)
    got = []
    for g in groups:
        nets = g['layers']['nets']
        its = next((c for b, c in cost if b & nets.keys()), None) if g['lead']['is'] == 'strobe' else None
        if its is not None:
            on, n = main_layers([(frozenset(way), 1) for way, _vias in nets.values()])
            got.append({'name': g['name'], 'layer': min(on, key=lambda L: (list(its) + [L]).index(L), default=None), 'on': n, 'tracks': g['nets'],
                        'layers': dict(collections.Counter(' > '.join(way) for way, _vias in nets.values()).most_common()), 'cost': its})
            log('route_bus: ' + words(got[-1]))
    return got


def words(b):
    """what `on_board` found of a byte, in a line: where its tracks run, and what the whole of it would have cost on the cheapest layer, the next and its own"""
    its = [(L, x - min(b['cost'].values())) for L, x in b['cost'].items()]
    its = its[:2] + [t for t in its[2:] if t[0] == b['layer']]
    return (f"{b['name']}: {b['on']} of {b['tracks']} tracks on {b['layer']}" + ''.join(f', {n} on {L}' for L, n in b['layers'].items() if L != b['layer'])
            + ('; the whole byte would cost ' + ', '.join(f'{x:.1f} vias more on {L}' if n else f'least on {L}' for n, (L, x) in enumerate(its)) if its else ''))


class Layered:
    """Search's half: `byte_of` {lane: its byte (the lanes of it)}, `on_of` {lane: the layers it runs on between the parts, as it stands or stood last}, `seeking`: the places are still looked for"""

    def set_bytes(self, bytes_=(), price=0.0, held=0.0, planes=()):
        """`bytes_` [(lane, ..)], a pair by its first leg; what a track off its byte's layer costs, in vias: `price`, and `held` while the places are looked for; `planes`: the layers that are no byte's"""
        self.byte_of, self.off_price, self.held_price, self.planes, self.seeking = {k: tuple(b) for b in bytes_ for k in b}, price, held, frozenset(planes), False
        self.on_of, self.there = {}, None

    def off_now(self):
        """what a track off its byte's layer costs as the search stands"""
        return self.held_price if self.seeking else self.off_price

    def byte(self, b, but=None):
        """[({its layers}, its tracks)] of the lanes of byte `b`, all but one"""
        return [(self.on_of[j], self.lanes[j].legs) for j in b if j != but and j in self.on_of]

    def owes_layer(self, k):
        """(the layers a way of lane k runs on between its parts) -> the vias it owes for them, its fellows as they are: none on the layer most of them have, or, where nobody has one yet, on any that
        is no plane's; None: nothing, whatever they are"""
        b = self.byte_of.get(k)
        if b is None or self.there is not None:
            return None
        to = main_layers(self.byte(b, k), self.planes)[0]
        return lambda on: 0.0 if len(set(on)) == 1 and (on[0] in to if to else on[0] not in self.planes) else self.off_now() * self.lanes[k].legs

    def off_layer(self, k):
        """...for the way it has"""
        owed = self.owes_layer(k)
        return 0.0 if owed is None else owed(self.way[k][5]['on'])

    def off_twice(self):
        """what the lanes' shares come to beyond each track off its byte's layer, once: of a byte that lies half on one layer and half on another each half pays for the other"""
        if not self.byte_of:
            return 0.0
        return sum(self.off_layer(k) for k in self.byte_of if self.way.get(k) is not None) - self.off_now() * sum(tracks_off(self.byte(b), self.planes) for b in dict.fromkeys(self.byte_of.values()))

    def told_there(self, k, c, tables):
        """what lane k would pay at the least on each layer, as its question `c` (Choice) has worked it out: `tables` [Prices]; kept where that is asked for (ask_layers)"""
        if self.there is not None:
            got, tables = {}, [c.whole(h) for h in tables]
            self.there[k] = got
            for n, (_a, _b, _tip, on) in enumerate(c.kinds):
                if len(set(on)) == 1:
                    got[on[0]] = min(got.get(on[0], float('inf')), *(float(m[n].min()) for m in tables))

    def ask_layers(self):
        """{lane of a byte: {layer: what it would pay there at the least}} as the field stands, all others where they are, its byte left out of account; nothing moves"""
        was, pen, self.pen, self.there = dict(self.way), self.pen, True, {}
        self.forget(1000.0)         # (nobody put off, as in `again`)
        for k in self.byte_of:
            for h in (*self.hang(k), k):
                self.off(h)
            self.ask(k)
            self.put_back(was)
        self.recall()
        self.pen, got, self.there = pen, self.there, None
        return got

    def bytes_said(self):
        """[(its lanes, its layer or None, {layer: what all of it would cost there at the least, in vias}, the cheapest first, no plane's)] of each byte, as the field has settled: for a lane that would
        pay more there than elsewhere and for being off it, that"""
        its = list(dict.fromkeys(self.byte_of.values()))
        there = self.ask_layers() if its and all(self.way.get(k) is not None for k in self.lanes) else {}
        got = []
        for b in its:
            ways = [(there[k], min(there[k].values()) + self.off_price * self.lanes[k].legs) for k in b if there.get(k)]
            rows = self.gap_of[b[0]].A.rows                            # (of two as cheap the one nearer to the pads first)
            cost = {L: round(sum(min(t.get(L, off), off) for t, off in ways), 3) for L in {L for t, _off in ways for L in t if L not in self.planes}}
            cost = dict(sorted(cost.items(), key=lambda t: (t[1], rows.index(t[0]))))
            got.append((b, min(main_layers(self.byte(b), self.planes)[0], key=[*cost, *rows].index, default=None), cost))
        return got

    def told_bytes(self):
        """how many tracks of the bytes run on their byte's layer, in words"""
        its = [self.byte(b) for b in dict.fromkeys(self.byte_of.values())]
        n = sum(t for b in its for _on, t in b)
        return f", on their byte's layer {n - sum(tracks_off(b, self.planes) for b in its)} of {n} tracks" if n else ''
