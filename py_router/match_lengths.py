"""The nets of a memory bus and of every length rule of the board, and the two lines of each fast pair, brought together on the finished board: in time, or in length.

    python3 py_router/match_lengths.py IN.kicad_pcb OUT.kicad_pcb [--given BOARD] [--tolerance PS]

The bits of a byte and the strobe they are read by have to arrive together, so a designer draws the short ones in meanders. No step
that lays a track knows how long the others of its group will be; here every net is laid and none needs the room any more. A net that
is too short is made longer where it runs straight and the ground beside it is free (meander_room); none is made shorter, no via comes
or goes, no other net's track moves.

WHICH NETS, AND BY WHAT. The groups that a length or skew rule of the board's own (.kicad_dru) holds together, by their length, as KiCad
grades them (check_drc.length_groups). And, with rules or without, the groups of the board's DDR memories, told by the nets' names
(length_matching.classify_ddr_nets), between the controller and each memory, by the time a signal takes (signal_time): each net of a byte
to within TOLERANCE ps of its strobe, and to within half of it where there is ground; each address and command, which is read once a clock
where a bit is read twice, to within ADDRESSES ps of the clock. A net that a rule holds as well stays inside that rule. A synchronous DRAM without strobes, and a HyperRAM, whose strobe is all it
has of a DDR's, are slow enough to do without. The lanes of a link that a clock pair of its own reads, a MIPI camera's or an HDMI port's (fast_nets.clocked_links):
each to within TOLERANCE ps of that clock. And the groups that a datasheet holds together, as the skill that read it has recorded them
(fast_nets), by whichever of the two it says.

THE TWO LINES OF A PAIR are made equally long too, from end to end where it runs on through capacitors or resistors in series: of each
pair that a skew rule of the board, or the record of the step that laid it, holds together, within what that allows; and, whether anybody
asks or not, of each that is fast by what it is called (fast_nets: PCIe, HDMI, MIPI, LVDS, Ethernet and the like), within what its
datasheet allows where the skill has recorded that, else within 0.1 mm, as KiCad's own skew tuner does it. USB 2, CAN and the inputs of an
amplifier do without. Where nobody says how long, a mm counts by the time it takes on its layer. The two lines of a memory's strobe and
clock are first drawn out together, as far as its nets ask, then made equal, and its nets are drawn out to them then; those of all other
pairs are made equal after every group. A line that took a long way round, and a pair whose lines run on different layers, are named:
that is for the route to mend.

HOW LONG. As a length rule says; under a skew rule each net against the longest of its group, as KiCad has it. In a DDR's group the strobe,
or the clock, is LED: if some of its nets take longer it is made longer first, before any other net takes the ground beside it, as far as
its nets can follow it; then they are drawn out to it. A lead so long that hardly a net can follow it is a fault of the routing and is
named as one: its nets are then drawn out to one another, as near to it as they can come. None is drawn out to one that takes more than
FAR_OUT times as long as is usual in its group.

HOW. The outer layers first, where nothing but the bus's own ground is beside a track; in as few bumps as give the length, SHORT_REACH far,
FAR_REACH where that is not enough. The arms of a meander stand three tracks' widths apart where there is ground for it, as close as the
clearance where another net needs it: close arms take from each other's delay, which is counted (signal_time). Once all is drawn, close arms
that have room now are drawn apart (_spread): the same delay on less track. A pair's two tracks are
drawn from ONE meander, their gap as it was, and what one of them lacks of the other by bumps of its own. Every new track is asked of all
that the route step holds a track to (pcb_modification.track_clears_fn), parts no other net's pour from a pad (pour_guard) and lies in no
band that the board keeps apart (keep_away). Where a KiCad is there its own fill has the last word: what it finds unconnected afterwards
and not before gives back the meanders on the layers of that net's pours.

What stays as it is: the tracks of the board the run was GIVEN, held ones and arcs; without --given every locked one. The nets
matched, and those that got a part of what they lack, are recorded as such (protected_nets), so that no later step rips them or
takes their meanders out.
"""
import collections
import json
import math
import os
import re
import sys

import numpy as np

import meander_room
import routing_defaults as RD
from allot_ground import Ground
import rules_said
from progress_stages import a_run, line_callback, ticking

KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

#: (ps) How far from its strobe a net of a DDR's byte may arrive: what AMD's Zynq-7000 PCB Design Guide UG933 (v1.12, 27 September 2016), table 5-9,
#: asks for of a DDR3 at its top speed. Half of it is what a net is brought to where there is ground
TOLERANCE = 10.0
#: (ps) How far from its clock an address or a command may arrive, and what it is brought to. It is read once a clock, a bit twice, and the same guide lets it be
#: 30 at that top speed, and a bit 15, with a memory rated one speed faster (ALLOWED). Designers draw them out less as well: on 28 boards of theirs half of
#: 842 bits arrive within 4 ps of their strobe, and half of 624 addresses within 22 of the clock
ADDRESSES = 25.0
#: (ps) Up to so far off an address stays where bringing it nearer would put another one out, and no track steps aside for it: the guide lets it be that at the
#: top speed with a memory rated 1866
NO_MATTER = 50.0
#: What a DDR has whose addresses are read once a clock: a row and a bank of their own; or it is a kind that takes them over CA0 and on, and does so too. The
#: others that do (LPDDR2, LPDDR3, LPDDR5) read them twice, as they read the bits, and hold them to TOLERANCE
ONCE, ONCE_TOO = {'BA', 'BG', 'ACT', 'RAS/CAS'}, ('DDR5', 'LPDDR4')
#: How far inside its limit a net is brought, where the limits leave that much, and what is not worth a bump
SURE, WORTH = {'mm': 0.3, 'ps': 1.0}, {'mm': 0.02, 'ps': 0.3}
#: A net whose meanders' own arms take more than so many times its limit from its delay is named: what they take is worked out (signal_time) to a tenth of it, at worst to a quarter,
#: and there a quarter of it is the limit itself
MUCH = 4
#: (mm) how far inside the longest that a rule lets a net be it stops: KiCad rounds the ends of every piece, and its length, to a whole nanometre
HAIR = 0.001
#: (mm) How far a bump reaches from its track: as designers draw them, and where that is not enough
SHORT_REACH, FAR_REACH = 1.0, 2.0
#: How far two arms of a net's meander stand apart, in widths of its track, never less than the clearance: the first that gives what it lacks
WIDE = 3, 2, 1
#: The same for the few bumps that one line of a pair gets for itself: at last as close as the clearance, where a track is wider than that
CLOSE = *WIDE, 0
#: (mm) Two tracks of a pair farther apart than this, middle to middle, are two tracks, and what they have to run beside each other
BESIDE, TOGETHER = 0.6, 0.5
#: How often at most a group is drawn out anew after a net stayed short, and how many times the usual time in it one may take that others are drawn out to
TURNS, FAR_OUT = 6, 3.0
#: (ps) How far beyond its limit a net is still called near enough where two ways to draw a group are compared: one that goes from 9.98 to 10.1 ps
#: has lost nothing, and to refuse the second way for it would leave others out by far more
BARELY = 0.5
#: (ps) How far a lane may arrive from its link's clock, where that is more than TOLERANCE. An HDMI or DVI receiver brings the pairs together by itself: HDMI lets them
#: leave the transmitter a fifth of a character apart (TI's HDMI Design Guide of 2007: 888 ps at 225 MHz), and that is 333 ps at the 600 MHz of HDMI 2.0
LINKS = {'HDMI, DVI or DisplayPort': 50}
#: How often at most the ground is shared out anew, with one group more left as it was
AGAIN = 3
#: How many of the things that stand in a net's way are named
NAMED = 8
#: How many nets a group has at least
LEAST = 4
#: (mm) How equal the two lines of a fast pair are made where nobody says how equal they have to be: as KiCad's own skew tuner does it
EQUAL = RD.LENGTH_MATCH_TOLERANCE
#: A part of more pads than this is an end of a link, a chip or a connector; one of fewer mostly stands in its way
FEW = 4
#: A line of a pair that is so many times as long as its partner, and at least so many mm longer, took a long way round
ROUND = 1.25, 3.0
#: A pair whose lines run beside each other for less than this share of their way, and for more than so many mm apart, is laid as two single tracks: 80 of
#: 466 fast pairs on our boards were, 5 of 445 on those of designers
ALONE = 0.5, 10.0
#: (mm) Two lines that run on different layers for more than this need not be as long as each other to arrive together
SPLIT = 2.0
#: (mm) How far from edge to edge two tracks may lie and still run beside each other
NEAR = 0.6
#: What a DDR's interface has that no other memory's has as well: a strobe, and a command of a DRAM's own; and the nets that the others are read by
STROBE, COMMANDS, LEADS = 'DQS', {'BA', 'BG', 'CA', 'CKE', 'ODT', 'ACT', 'RAS/CAS'}, ('strobe', 'clock')
#: (ps) How far apart AMD's UG933, tables A-1 to A-4, lets a net and its strobe be, and an address and its clock, where a controller runs at its own
#: top speed {Mb/s: {Mb/s that the memory is rated for: ps}}: the lower of DDR3 and DDR3L
ALLOWED = {
    'strobe': {1333: {1333: 10, 1600: 15, 1866: 56, 2133: 69}, 1066: {1066: 10, 1333: 45, 1600: 50, 1866: 91, 2133: 104},
               800: {800: 10, 1066: 72, 1333: 107, 1600: 113, 1866: 150, 2133: 150}},
    'clock': {1333: {1333: 10, 1600: 30, 1866: 50, 2133: 60}, 1066: {1066: 10, 1333: 83, 1600: 103, 1866: 123, 2133: 133},
              800: {800: 10, 1066: 85, 1333: 150}}}
#: {another kind of memory: (whose limits, ps between a net and its strobe, between an address and its clock (None: no one figure), by which the clock may come before a strobe)}:
#: UG933 table 5-9, and AMD's guide for the Versal, UG863 (v1.12, 16 June 2026), "Timing Constraint Rules"
LIMITS = {'DDR2': ('AMD UG933', 20, 25, 0), 'LPDDR2': ('AMD UG933', 10, 10, 0), 'DDR4': ('AMD UG863', 100, None, 149), 'LPDDR4': ('AMD UG863', 100, 100, 150),
          'DDR5': ('AMD UG863', 50, 50, 149), 'LPDDR5': ('AMD UG863', 50, 50, 50)}


class Group:
    """Nets that belong together. KIND 'length': every one from LOW to HIGH mm long; 'skew': every one between LOW and HIGH mm shorter than the
    longest; both as a rule of the board says (DECLARED) and by all of a net's copper, as KiCad measures it. 'time': every one of them arrives within
    HIGH ps of the LEADS, the strobe or the clock it is read BY, ENDS {net: (pad, pad)} what it is timed between; MATES {net: its partner in a pair}.
    AIM: the ps from them that it is brought to where there is ground (half of HIGH); STAY: how far off it may stay before others are put out of theirs, or
    step aside, for it (HIGH); LINES: how many ps the two lines of a lead may be from each other (HIGH).
    TOLD: a datasheet says so, by the record of the skill that read it, or the nets' names, that it is a LINK of pairs (fast_nets.clocked_links); MEMORY what kind it is, as far as
    its nets' names say it (memory_kind)"""

    def __init__(self, name, kind, nets, low, high, declared=True, ends=None, by='', leads=(), mates=None, told=False, memory='', aim=None, stay=None, lines=None, link=False):
        self.name, self.kind, self.nets, self.low, self.high, self.memory = name, kind, list(nets), low, high, memory
        self.aim, self.stay, self.lines = high / 2 if aim is None and high else aim, stay or high, lines or high
        self.declared, self.ends, self.by, self.leads, self.mates, self.told = declared, ends or {}, by, list(leads), mates or {}, told
        self.unit, self.link = 'ps' if kind == 'time' else 'mm', link
        self.lengths, self.start, self.ways, self.arms = {}, {}, {}, {}

    def read(self, pcb, times=None):
        """its nets measured on the board as it stands, in its unit (`start`: the first time); None for one that no track joins"""
        if self.unit == 'mm':
            from net_queries import net_match_length
            self.lengths = {n: net_match_length(pcb, n) for n in self.nets}
        else:
            from signal_time import SignalTime
            times = times or SignalTime(pcb)
            self.ways = {n: times.way(n, *self.ends[n]) for n in self.nets}
            self.lengths = {n: way and times.of(way, self.ways.get(self.mates.get(n))) for n, way in self.ways.items()}
            # (what the arms of its own meanders take, a partner's part left out)
            self.arms = {n: way.copper - (times.of(way) if self.mates.get(n) else self.lengths[n]) for n, way in self.ways.items() if way}
        self.start = self.start or dict(self.lengths)

    def lead(self, lengths=None):
        """when its strobe or clock arrives, in the middle of its two tracks; without one, when the middle one of its nets does"""
        lengths = lengths or self.lengths
        its = [lengths[n] for n in self.leads if lengths.get(n) is not None]
        if its:
            return sum(its) / len(its)
        its = sorted(l for l in lengths.values() if l is not None)
        return its[len(its) // 2] if its else None

    def window(self, lengths=None):
        """(from, to) what a net of it may be, either None where nothing is asked; None where nobody can say: a skew group with a net that no track
        joins yet has no longest one"""
        if self.kind == 'length':
            return self.low, self.high
        lengths = lengths or self.lengths
        if self.kind == 'time':
            lead = self.lead(lengths)
            return None if lead is None else (lead - self.high, lead + self.high)
        its = list(lengths.values())
        if not its or None in its:
            return None
        return None if self.high is None else max(its) - self.high, max(its) - (self.low or 0.0)

    def apart(self, lengths=None):
        """{net: what it is too short (below 0) or too long}, with its nets as they are, or as LENGTHS says"""
        lengths = lengths or self.lengths
        low, high = self.window(lengths) or (None, None)
        out = {n: l - low if low is not None and l < low - 1e-6 else l - high if high is not None and l > high + 1e-6 else 0.0
               for n, l in lengths.items() if l is not None}
        return {n: d for n, d in out.items() if d}

    def worst(self, lengths=None):
        """how far from its lead the net is that is farthest from it, or by how much the one farthest out of a rule's limits is out of them"""
        lengths = lengths or self.lengths
        its = [abs(l - self.lead(lengths)) for l in lengths.values() if l is not None] if self.unit == 'ps' else [abs(d) for d in self.apart(lengths).values()]
        return max(its, default=0.0)


class Pair:
    """The two lines of a differential pair from end to end, SIDES ([net], [net]): several nets each where it runs on through parts in series, partner beside
    partner. They are to be equally long within LIMIT mm, BY 'length' as KiCad measures it where a rule of the board, the record of the step that laid them or
    a datasheet says how long; else by the 'time' that their copper takes, each layer at its own speed, which is all that counts where the one runs outside
    and the other between two planes (PS: the limit in ps). All in mm of their track. ENDS {net: (pad, pad)}: the way of its signal; ALL_COPPER: that all of a
    net counts, as KiCad counts it, else that way alone. WHY: the rule, whoever recorded it, or the fast link that it is by name (ASKED False). LED: the ps
    that a net of the group read by the two may be from them. The group brings them together itself, to within half of that by when their 'signal' arrives;
    where they are farther apart than LED, or run on different layers, that is all that is asked"""

    def __init__(self, sides, limit, ends, why, asked=True, all_copper=False, by='length', ps=None, led=None):
        self.sides, self.limit, self.ends, self.why, self.asked, self.all = sides, limit, ends or {}, why, asked, all_copper or not ends
        self.by, self.ps, self.led, self.per = by, ps, led, 0.0             # (`per`: the ps that a mm of its tracks takes)
        self.mates = {a: b for two in zip(*sides) for a, b in (two, two[::-1])}
        self.mm, self.ways, self.was = {}, {}, None

    @property
    def nets(self):
        return [n for side in self.sides for n in side]

    def read(self, pcb, times):
        """its nets measured on the board as it stands: `mm` {net: as KiCad counts it, None for one that no track joins}, `ways` {net: signal_time.Way}; and
        `was`, the two at the first time"""
        from net_queries import net_match_length
        self.times, self.mm = times, {n: net_match_length(pcb, n) if self.all else net_match_length(pcb, n, 'pin_pair', pads=self.ends[n]) for n in self.nets}
        self.ways = {n: times.way(n, *self.ends[n]) for n in self.nets if n in self.ends}
        ways = list(self.ways.values())
        if ways and None not in ways and not self.per:
            self.per = math.fsum(way.per_mm * way.mm for way in ways) / max(math.fsum(way.mm for way in ways), 1e-9)
            self.limit = self.ps / self.per if self.ps and self.per else self.limit
        first, self.was = self.was is None, self.was or (self.mm, self.ways)
        if self.led and self.per and self.by == 'time' and (self.split() or first and abs(self.longer() or 0.0) > self.led / self.per):
            self.by, self.limit = 'signal', max(self.limit, self.led / 2 / self.per)

    def longer(self, was=False):
        """by how much its first line is longer than the second, now or as it WAS; None where a net of it is not joined by tracks"""
        mm, ways = self.was if was else (self.mm, self.ways)
        if None in mm.values() or self.by != 'length' and (None in ways.values() or not self.per):
            return None
        long = (lambda n: mm[n]) if self.by == 'length' else (lambda n: ways[n].copper / self.per) if self.by == 'time' else (
            lambda n: self.times.of(ways[n], ways[self.mates[n]]) / self.per)
        one, two = (math.fsum(map(long, side)) for side in self.sides)
        return one - two

    def apart(self):
        """whether the two are farther apart than they may be"""
        d = self.longer()
        return d is not None and abs(d) > self.limit + 1e-6

    def split(self, was=False):
        """{layer: mm that the first line runs there more than the second}, now or as it WAS, where the two run on different layers for more than SPLIT mm"""
        out, ways = collections.Counter(), self.was[1] if was else self.ways
        for side, sign in zip(self.sides, (1, -1)):
            for p in (p for n in side for p in (ways[n].pieces if ways.get(n) else ()) if p[5] is not None):
                out[p[5]] += sign * math.hypot(p[3] - p[1], p[4] - p[2])
        return dict(out) if (math.fsum(map(abs, out.values())) - abs(math.fsum(out.values()))) / 2 > SPLIT else {}

    def beside(self):
        """(mm that its two lines ran beside each other the first time, mm of the shorter of them), of the ways of their signal"""
        from net_queries import diff_pair_coupling
        ways, near = self.was[1], 0.0
        if not ways or None in ways.values():
            return None
        for a, b in zip(*self.sides):
            its = [[p[0] for p in ways[n].pieces if p[0] is not None] for n in (a, b)]
            near += diff_pair_coupling(None, a, b, None, NEAR, p_tracks=its[0], n_tracks=its[1], obstruction=False)['coupled_mm']
        of = min(math.fsum(ways[n].mm for n in side) for side in self.sides)
        return min(near, of), of

    def name(self, pcb):
        return ' / '.join(' + '.join(pcb.nets[n].name for n in side) for side in self.sides)


def pairs_on(pcb, board):
    """[Pair]: the differential pairs of the board PCB, read from the file BOARD, whose two lines are to be equally long: those that a skew rule of the
    board holds to each other, or the record of the step that laid them; those of a link whose datasheet the skill find-high-speed-nets has read; and
    those that are fast by what they are called (fast_nets), within EQUAL. A pair of the last two that runs on through parts in series is one from end to
    end"""
    from check_drc import _recorded_lanes, recorded_chain_groups, skew_rule_groups
    from diff_xnet import find_ac_coupled_xnets
    from fast_nets import link_of_nets, recorded_groups
    from net_queries import find_differential_pairs, pin_pair_pads
    from routing_config import DiffPairNet
    name, out, taken = {i: n.name for i, n in pcb.nets.items()}, [], set()

    def add(sides, limit, why, lanes):
        """a pair that is graded: by all its copper, or between the pads that LANES {name of a net: [REF.PAD, REF.PAD]} tells"""
        if not taken & {n for side in sides for n in side}:
            ends = {n: pin_pair_pads(pcb, n, lanes[name[n]]) for side in sides for n in side} if lanes else ends_of(pcb, list(zip(*sides)))
            out.append(Pair(sides, limit, ends, why, all_copper=not lanes))
    for rule, ids in skew_rule_groups(board, pcb)[0]:
        if rule.within_diff_pairs and rule.max_mm is not None:
            lanes = _recorded_lanes(board, rule)
            add(([ids[0]], [ids[1]]), rule.max_mm, rule.name, lanes if all(name[i] in lanes for i in ids) else None)
    for chain, p, n in recorded_chain_groups(board, pcb):
        add((list(p), list(n)), chain['tolerance_mm'], 'the pair step', chain.get('pads') or None)
    taken |= {n for q in out for n in q.nets}
    left = {k: q for k, q in find_differential_pairs(pcb, ['*']).items() if q.is_complete}
    # {net: ({'mm' or 'ps': what its datasheet allows}, whose)}; two nets that a record holds together are a pair whatever they are called
    told = {}
    for why, nets, most, _by, two in recorded_groups(pcb, board):
        if two:
            told.update((n, (most, why)) for n in nets)
            if len(nets) == 2 and not any({q.p_net_id, q.n_net_id} == set(nets) for q in left.values()):
                left[why] = DiffPairNet(why, *nets, *(name[n] for n in nets))
    left = {k: q for k, q in left.items() if not taken & {q.p_net_id, q.n_net_id}}
    chains = [[(q.p_net_id, q.n_net_id) for q in x.members] for x in find_ac_coupled_xnets(pcb, left)[0]]
    done = {n for its in chains for q in its for n in q}
    for its in [*chains, *([(q.p_net_id, q.n_net_id)] for q in left.values() if q.p_net_id not in done)]:
        most, why = next((told[n] for q in its for n in q if n in told), ({}, None))
        asked, why = why is not None, why or link_of_nets(pcb, [n for q in its for n in q])
        ends = why and ends_of(pcb, its)
        if ends:
            out.append(Pair(tuple(map(list, zip(*its))), most.get('mm', EQUAL), ends, why, asked, by='length' if 'mm' in most else 'time', ps=most.get('ps')))
    return out


def ends_of(pcb, pairs):
    """{net: (pad, pad)}: the way of the signal on each net of a pair, or of the PAIRS [(net, partner)] that parts in series join to one: between places
    where both lines are, a part that each has one pad on, or the two parts that carry them on to the next pair. The two places farthest from each other,
    those at parts of more than FEW pads before any other. None where there are no two"""
    from kicad_parser import non_aperture_pads
    whose, size, out = {n: k for k, q in enumerate(pairs) for n in q}, {}, {}
    for k, q in enumerate(pairs):
        on, onward = [{}, {}], {}
        for side, net in enumerate(q):
            for pad in pcb.pads_by_net.get(net, ()):
                ref = pad.component_ref
                on[side].setdefault(ref, []).append(pad)
                its = non_aperture_pads(pcb.footprints[ref]) if ref in pcb.footprints else []
                size[ref] = len(its)
                far = next((p.net_id for p in its if p is not pad), 0) if len(its) == 2 else 0
                if whose.get(far, k) != k:
                    onward.setdefault(whose[far], {})[side] = pad
        first = [(its[0], its[1]) for _j, its in sorted(onward.items()) if len(its) == 2]
        places = [(size[r] > FEW, r, on[0][r][0], on[1][r][0]) for r in sorted(set(on[0]) & set(on[1])) if len(on[0][r]) == 1 == len(on[1][r])]
        large = [w[2:] for w in places if w[0]]
        apart = lambda a, b: math.dist((a[0].global_x, a[0].global_y), (b[0].global_x, b[0].global_y))        # noqa: E731
        if len(first) == 1:
            rest = large or [w[2:] for w in places]
            two = (first[0], max(rest, key=lambda w: apart(first[0], w))) if rest else None
        elif first:
            two = max(((a, b) for i, a in enumerate(first) for b in first[i + 1:]), key=lambda t: apart(*t))
        else:
            rest = large if len(large) > 1 else [w[2:] for w in places]
            two = max(((a, b) for i, a in enumerate(rest) for b in rest[i + 1:]), key=lambda t: apart(*t), default=None)
        if two is None:
            return None
        out.update({net: (two[0][side], two[1][side]) for side, net in enumerate(q)})
    return out


def groups_on(pcb, board, tolerance=None):
    """[[Group]]: what is to be matched on the board PCB, read from the file BOARD, one list after the other: the groups of its rules, those that the skill
    find-high-speed-nets has recorded from datasheets, and of the memory nearest to each controller, then of those further on; [] where there is nothing"""
    from check_drc import length_groups
    from fast_nets import clocked_links, recorded_groups
    from signal_time import SignalTime
    ids, times = {n.name: i for i, n in pcb.nets.items() if n.name}, SignalTime(pcb)
    # (a rule in picoseconds, over a tuning profile, is named by the grade: KiCad times such a net by that profile alone)
    rules = [Group(g['rule'], g['kind'], [ids[n] for n in (*g['lengths'], *g['unmeasured'])], g['min'], g['max'])
             for g in length_groups(pcb, board) if g['unit'] == 'mm']
    waves = dram_groups(pcb, board, tolerance, times)
    held = {n for wave in waves for g in wave for n in g.nets}
    for name, nets, most, by, two in recorded_groups(pcb, board):
        nets = [n for n in nets if n not in held]           # (a DDR's are held to their strobe or clock already)
        if two or len(nets) < 2:
            continue            # (the two lines of pairs: pairs_on)
        if 'mm' in most:
            rules.append(Group(name, 'skew', nets, None, most['mm'], told=True))
        else:
            _timed_groups(pcb, times, waves, name, nets, most['ps'], 'clock', [n for n in by if n in nets], 2, told=True)
    # (the lanes of a link and its clock, by their names, where nobody has recorded them. TOLERANCE is less than AMD's UG863 lets a D-PHY's lane be from its clock at 4.5 Gb/s, 17 ps)
    held |= {n for _name, nets, _most, _by, two in recorded_groups(pcb, board) if not two for n in nets}
    for name, nets, clock, ends in clocked_links(pcb):
        if held.isdisjoint(nets):
            mates = {a: b for k in range(0, len(nets), 2) for a, b in (nets[k:k + 2], nets[k:k + 2][::-1])}
            waves = waves or [[]]
            most = next((ps for kind, ps in LINKS.items() if f'({kind})' in name), TOLERANCE)
            waves[0].append(Group(name, 'time', nets, None, tolerance or most, False, ends, 'clock', clock, mates, told=True, link=True))
    return [rules + (waves[0] if waves else []), *waves[1:]] if rules or waves else []


def timed_pairs(pcb, board, links=True):
    """{either net of a pair: (how many other nets are timed to it, mm of the longest straight way in its group)} for the pairs that a group is read by, the
    strobes and clocks of the board's memories, and for all pairs of a LINK that a clock of its own reads: what such a pair takes too much, each of the others has to be drawn
    out by afterwards"""
    out = {}
    for g in (g for wave in groups_on(pcb, board) for g in wave if links or not g.link):
        for n in g.mates if g.kind == 'time' else ():
            others = {m for m in g.nets if m not in ((n, g.mates[n]) if g.link else g.leads)}
            if others:
                had, longest = out.get(n, (set(), 0.0))
                out[n] = had | others, max(longest, *(_straight(*g.ends[m]) for m in g.nets if m in g.ends))
    return {n: (len(its), longest) for n, (its, longest) in out.items()}


class Wider:
    """For a step that draws tracks wider and moves none (route.py --rails-only): the nets NETS, matched on PCB, read from the file BOARD. Their lengths stay, but on an outer layer a signal is slower
    in a wide track, by 1 or 2 %. `nets`: the single tracks among them that a group here holds to a limit"""

    def __init__(self, pcb, board, nets):
        from net_queries import find_differential_pairs
        with rules_said.quietly():
            self.pcb, self.groups = pcb, [g for wave in groups_on(pcb, board) for g in wave if not set(nets).isdisjoint(g.nets)]
        twos = {n for q in find_differential_pairs(pcb, ['*']).values() for n in (q.p_net_id, q.n_net_id)}
        self.nets = {n for g in self.groups for n in g.nets if n in nets and n not in twos and n not in g.mates}
        for g in self.groups:
            g.read(pcb)
        self.was = [g.apart() for g in self.groups]

    def kept(self, changes):
        """of CHANGES [(a track, its pieces, which lie on the board now)] those by which no net is out of a limit that it kept, or farther out than it was: the tracks of one that would be lie there
        as before, or those of its whole group where it was not drawn wider itself"""
        while True:
            back, wide = set(), self.nets & {s.net_id for s, _pieces in changes}
            for g, was in zip(self.groups, self.was):
                g.read(self.pcb)
                for n, off in g.apart().items():
                    if abs(off) > abs(was.get(n, 0.0)) + (WORTH[g.unit] if n in was else 0.0):
                        back |= {n} & wide or wide.intersection(g.nets)
            if not back:
                return changes
            gone = {id(p) for s, pieces in changes if s.net_id in back for p in pieces}
            self.pcb.segments = [s for s in self.pcb.segments if id(s) not in gone] + [s for s, _pieces in changes if s.net_id in back]
            self.pcb._foreign_seg_arr_cache = None
            changes = [(s, pieces) for s, pieces in changes if s.net_id not in back]


def leads_first(pcb, board, config, results):
    """`draw_out_leads` for the pair step at its end: PCB the board as it stands, RESULTS the dicts of what this run has laid, whose `new_segments` are kept in
    step. Says what it did"""
    from kicad_parser import is_immutable_copper
    from pcb_modification import bump_copper_epoch
    there, name = {id(s) for s in pcb.segments}, lambda n: pcb.nets[n].name
    own = {id(s): s for r in results for s in r.get('new_segments') or () if s.net_id in config.timed_pairs and id(s) in there and not is_immutable_copper(s)}
    gone, new, said = draw_out_leads(pcb, board, config, own.values())
    put, first = {id(s): [] for s in gone}, {s.net_id: id(s) for s in reversed(gone)}
    for s in new:
        put[first[s.net_id]].append(s)
    for r in results if put else ():
        if r.get('new_segments'):
            r['new_segments'] = [p for s in r['new_segments'] for p in put.get(id(s), (s,))]
    if put:
        bump_copper_epoch(pcb)
    for two, others, longest, was, now in said:
        print(f"  {' / '.join(map(name, two))}: the longest straight way of the {others} net(s) timed to them is {longest:.1f} mm, theirs was {was:.1f}: "
              + (f"drawn out to {now:.1f}, while the ground beside them is free" if now > was + WORTH['mm'] else 'no ground beside them to draw them out'))
    return said


def draw_out_leads(pcb, board, config, own):
    """THE GROUND BESIDE A STROBE OR A CLOCK IS FREE WHEN IT IS LAID, before all that is timed to it, and never again. No net of its group will be shorter than the
    straight way between its own pads, and none can be drawn in: a pair that a group is read by, laid shorter than the longest of these ways by more than half of
    what the group may be apart, is drawn out to that here, as far as the ground lets it, for `match` to bring the others to it, and it to them, once they are laid. PCB, read from the file BOARD, whose tracks OWN
    are this run's, under the rules CONFIG. (the tracks that go, those that come for them, [(its two nets, how many others, mm of that longest way, its mm
    before, its mm now)])"""
    from net_queries import find_differential_pairs
    from signal_time import SignalTime
    was, times, said = list(pcb.segments), SignalTime(pcb), []
    pairs = {a: b for q in find_differential_pairs(pcb, ['*']).values() for a, b in ((q.p_net_id, q.n_net_id), (q.n_net_id, q.p_net_id))}
    tuner = _Tuner(pcb, board, config, {id(s): s for s in own}, pairs, times)
    for wave in groups_on(pcb, board):
        for g in wave:
            g.read(pcb, times)
        wave = _Wave(tuner, wave, lambda *_a: None)
        held, mm = wave.held(), lambda two: max(tuner.ways[n].mm for n in two)                              # noqa: E731
        for g in wave.ddr:
            longest, others = max(_straight(*ends) for ends in g.ends.values()), sum(n not in g.leads for n in g.nets)
            for two in sorted((n, g.mates[n]) for n in g.leads if n < g.mates.get(n, 0) and g.ways[n] and g.ways[g.mates[n]]):
                before, near = mm(two), g.lines / 2
                lacks = (longest - before) * sum(g.ways[n].per_mm for n in two) / 2
                if lacks > near:
                    at = sum(tuner.has(n, 'ps') for n in two) / 2 + lacks
                    _draw(tuner, {n: _Goal('ps', at, at + near, held.get(n, (0.0, math.inf))[1], near) for n in two}, {}, lambda _what: None)
                    said.append((two, others, longest, before, mm(two)))
    now, old = {id(s) for s in pcb.segments}, {id(s) for s in was}
    return [s for s in was if id(s) not in now], [s for s in pcb.segments if id(s) not in old], said


def _straight(a, b):
    """mm between two pads at 0, 45 and 90 degrees"""
    dx, dy = abs(a.global_x - b.global_x), abs(a.global_y - b.global_y)
    return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)


def dram_groups(pcb, board, tolerance=None, times=None):
    """[[Group]] of the board's DDR memories by the names of their nets: first the groups between each controller and the memory that their
    lines come to first, then those with the memories further on. TOLERANCE: the ps that every net of theirs may be from what it is read by, brought to
    within half of it; None: TOLERANCE for the bits, ADDRESSES for the addresses"""
    from length_matching import _ddr_read_name, classify_ddr_nets
    from signal_time import SignalTime
    ids = {n.name: i for i, n in pcb.nets.items() if i and n.name}
    names = classify_ddr_nets(sorted(ids))
    kinds, its_nets = {p: set(k) for p, k in names['interfaces'].items()}, {}
    for n in ids:
        its_nets.setdefault((_ddr_read_name(n) or {}).get('prefix'), []).append(n)
    waves, times = [], times or SignalTime(pcb)
    for key, nets in names['groups'].items():
        prefix = _ddr_read_name(nets[0])['prefix']
        has = kinds.get(prefix, set())
        if STROBE in has and has & COMMANDS:
            leads, kind = [n for n in nets if (_ddr_read_name(n) or {}).get('role') in LEADS], memory_kind(its_nets[prefix])
            # (the two lines of the clock itself stay as near to each other as those of a strobe)
            far = dict(aim=ADDRESSES - SURE['ps'], stay=NO_MATTER, lines=TOLERANCE) if tolerance is None and 'command' in key and (has & ONCE or kind in ONCE_TOO) else {}
            _timed_groups(pcb, times, waves, key, [ids[n] for n in nets], ADDRESSES if far else tolerance or TOLERANCE, LEADS['command' in key],
                          [ids[n] for n in leads], LEAST, memory=kind, **far)
    return waves


def _timed_groups(pcb, times, waves, name, nets, tolerance, by, leads, least, told=False, memory='', aim=None, stay=None, lines=None):
    """the NETS of a bus as Groups that arrive together within TOLERANCE ps, one for each part they go to from the one with the most pads: put into WAVES,
    that of the part which their lines come to first into the first; by the ways there on the copper, and by how far off they stand where no line is laid
    to all of them. BY what they are read, LEADS the nets of that; LEAST: how many nets a group has at least; MEMORY: its kind (memory_kind); AIM,
    STAY, LINES: a Group's"""
    from net_queries import find_differential_pairs
    on = {}                 # {part: {net: its pads there}}
    for n in nets:
        for p in pcb.pads_by_net.get(n, ()):
            on.setdefault(p.component_ref, {}).setdefault(n, []).append(p)
    # (the parts most of the group's nets go to: of them the one with the most pads is the controller, and no resistor is among them)
    parts = sorted((r for r, its in on.items() if len(its) >= max(least, len(nets) / 2)), key=lambda r: (-len(pcb.footprints[r].pads), r))
    if len(parts) < 2 and not (parts and told):
        return
    chip = pcb.footprints[parts[0]]
    ends = {r: {n: (on[parts[0]][n][0], on[r][n][0]) for n in on[r] if len(on[r][n]) == 1 == len(on[parts[0]].get(n, ()))} for r in parts[1:]}
    far = {r: math.dist((chip.x, chip.y), (pcb.footprints[r].x, pcb.footprints[r].y)) for r in ends}
    if not ends:
        # (each goes on through a resistor of its own: as far as that)
        two = {n: its[0] for n, its in on[parts[0]].items() if len(pcb.pads_by_net[n]) == 2}
        ends, far = {'their resistors': {n: (a, *(p for p in pcb.pads_by_net[n] if p is not a)) for n, a in two.items()}}, {'their resistors': 0.0}
    if len(ends) > 1:
        # (a line may pass by the part that stands nearer and come back to it from the other one: with the whole way matched first, no
        # track of the way to the other is left that may still be drawn out)
        ways = [{r: times.way(n, *ends[r][n]) for r in ends} for n in sorted(set.intersection(*map(set, ends.values())))]
        ways = [way for way in ways if None not in way.values()]
        far = {r: math.fsum(way[r].mm for way in ways) for r in ends} if ways else far
    mates = {a: b for q in find_differential_pairs(pcb, [pcb.nets[n].name for n in leads]).values()
             for a, b in ((q.p_net_id, q.n_net_id), (q.n_net_id, q.p_net_id))} if leads else {}
    for k, r in enumerate(sorted(ends, key=lambda r: (far[r], r))):
        its = list(ends[r])
        if len(its) >= least:
            while len(waves) <= k:
                waves.append([])
            waves[k].append(Group(f'{name}, {parts[0]} to {r}', 'time', its, None, tolerance, False, ends[r],
                                  by, [n for n in leads if n in its], {a: b for a, b in mates.items() if a in its and b in its}, told, memory, aim, stay, lines))


def memory_kind(names):
    """'DDR3', 'LPDDR4', ..: what kind of memory the NAMES of its nets say it is: in so many letters, or by a net that no other kind has -- a DDR4's bank group and its ACT, an
    LPDDR5's WCK, the commands a DDR5 or an LPDDR4 takes over CA0 and on; '' where they do not say it: a DDR2 and a DDR3 have the same nets, and other kinds are drawn with their names"""
    from length_matching import _ddr_read_name
    said = {m.upper() for n in names for m in re.findall(r'(?<![A-Za-z])(?:LP)?DDR[2-5]', n, re.IGNORECASE)}
    if said:
        return next(iter(said)) if len(said) == 1 else ''
    its = {(r['kind'], n) for n in names for r in [_ddr_read_name(n)] if r}
    kinds, last = {k for k, _n in its}, max((int(m) for k, n in its if k == 'CA' for m in re.findall(r'CA(\d+)', n)[-1:]), default=-1)
    if kinds & {'BG', 'ACT'}:
        return 'DDR4'
    if 'WCK' in kinds:
        return 'LPDDR5'
    return '' if 'BA' in kinds or last < 0 else 'DDR5' if last > 9 else 'LPDDR4' if last < 6 else ''


class _Piece:
    """A straight piece of a net's track from A to B, or of a pair's two from the line half way between them: the TRACKS it is made of
    [(net, [track], (its own ends), how far it lies to the left of the line)]"""
    __slots__ = ('layer', 'a', 'b', 'half', 'step', 'cut', 'gap', 'rim', 'tracks')

    def __init__(self, layer, a, b, tracks, gap):
        self.layer, self.a, self.b, self.tracks, self.gap = layer, a, b, tracks, gap
        width, apart = tracks[0][1][0].width, abs(tracks[0][3]) * 2
        # (from the line to the edge of what is drawn: at a corner the outer track of a pair stands off it a little more)
        self.half = width / 2 + apart / 2 / math.cos(math.pi / 8)
        self.step = (apart + width + gap) / 2                       # (half of what two arms stand apart)
        self.cut = max(self.step / 2, 0.3 * apart)                  # (what a corner is cut by: the inner track has to go round it)
        self.rim = apart / 2 * math.tan(math.pi / 8)                # (at the ends as well)

    @property
    def key(self):
        return self.layer, self.a, self.b


class _Goal:
    """What a net is to come to in its UNIT: WANT, never more than MOST, and never longer than LONGEST mm by KiCad's measure. LOOSE: how far it may be from
    its partner in a pair before a bump on one of the two alone brings them together"""
    __slots__ = ('unit', 'want', 'most', 'longest', 'loose')

    def __init__(self, unit, want=-math.inf, most=math.inf, longest=math.inf, loose=0.0):
        self.unit, self.want, self.most, self.longest, self.loose = unit, want, most, longest, loose


class _Tuner:
    """The board PCB, read from the file PATH, under the rules CONFIG, its tracks in FREE {id: track} to be drawn anew. PAIRS {net: its
    partner}; TIMES: the board's SignalTime"""

    def __init__(self, pcb, path, config, free, pairs, times):
        from kicad_dru import board_skew_rules
        from pcb_modification import track_clears_fn
        from pull_straight import _BesidePartner, _Exchange
        self.pcb, self.path, self.config, self.free, self.pairs, self.times = pcb, path, config, free, pairs, times
        self.began = dict(free)     # (those that a meander replaces go out of FREE)
        # (a rule of the board limits how much of a pair's way its two tracks may go apart)
        self.coupled = bool(board_skew_rules(path, kinds=('diff_pair_uncoupled',))[0])
        self.board, self.beside = _Exchange(pcb, config, free, narrow=True), [_BesidePartner(pcb, config) for _ in range(2)]
        self.clears = track_clears_fn(pcb, config, config.clearance, config.net_clearances, config.board_edge_clearance)[0]
        self.room = meander_room.Room(pcb, config, FAR_REACH)
        self.inner = set(pcb.board_info.copper_layers[1:-1])
        self.mm, self.added = {}, collections.Counter()     # {net: mm as KiCad measured it before}, {net: mm of track it got}
        self.ways, self.mates, self.ends = {}, {}, {}       # of the nets that are timed: {net: signal_time.Way}, {net: its partner}, {net: (pad, pad)}
        self.fast = {}              # {net: {id of its tracks on the way to a memory nearer by}}: they stay as they are
        self.per = {}               # {net: ps}: of the lines of a pair that are brought together by time: their mm are those of a track that takes so many ps a mm
        self.close = set()          # the nets whose meanders stand as close as they may: another needs the ground
        self.far = set()            # those that stayed short with bumps of SHORT_REACH: theirs reach FAR_REACH from the start
        self.refused = {}           # {a piece: how far a bump may reach there after one that reached further was refused}
        self.laid = []              # [([(net, layer, width, those that went, those that came)], how many bumps, [those that may be drawn anew], mm between two arms)], in turn
        self._ps, self._whole, self._runs, self._bumps = {}, {}, {}, {}
        self.lots = None            # (allot_ground.Ground: while it is there, whose ground is whose)
        self.aside = []             # (allot_ground.Ground.make: who stepped aside for whom)
        self.movable = set()        # the nets whose tracks may step aside for another

    def has(self, net, unit):
        """how long the net is now, in mm or in ps"""
        if unit == 'mm':
            return self.ways[net].copper / self.per[net] if net in self.per else self.mm.get(net, 0.0) + self.added[net]
        way, mate = self.ways[net], self.ways.get(self.mates.get(net))
        if self._ps.get(net, ())[:2] != (way, mate):
            self._ps[net] = way, mate, self.times.of(way, mate)
        return self._ps[net][2]

    def _on_the_way(self, net):
        """{id of a track: mm of it at its start, and at its end, that its net's way leaves out} of a net that is timed: no other track makes it later;
        None: any of the net's counts"""
        way = self.ways.get(net)
        if way is None:
            return None
        if self._whole.get(net, (None,))[0] is not way:
            on = {}
            for s, x, y, u, v, *_rest in way.pieces:
                if s is not None and id(s) not in self.fast.get(net, ()):
                    at = [math.hypot(p - s.start_x, q - s.start_y) for p, q in ((x, y), (u, v))]
                    was = on.get(id(s), (math.inf, 0.0, s))
                    on[id(s)] = min(was[0], *at), max(was[1], *at), s
            self._whole[net] = way, {i: (low, math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) - high) for i, (low, high, s) in on.items()}
        return self._whole[net][1]

    def singles(self, net, but=(), wide=1):
        """[_Piece] of the net's own, none of a track in BUT {id}; WIDE: in widths, how far the arms of a meander on them stand apart"""
        from pull_straight import _way
        out, way, gap = [], self._on_the_way(net), lambda w: max(w * wide, self.config.clearance)
        for layer, width, ends, tracks in self.runs(net):
            for a, b, its in zip(ends, ends[1:], tracks):
                x, y = _way(a, b)
                if any(id(s) in but or way is not None and id(s) not in way for s in its) \
                        or min(abs(x), abs(y), abs(abs(x) - abs(y))) > 1e-9 or math.dist(a, b) <= 2 * width:
                    continue
                # (what the way leaves out of a track, past a via or a pad it turns off at, is an end of the piece where no bump begins)
                tails = [(mm, min(math.dist(p, a), math.dist(p, b))) for s in its for p, mm in zip(
                    ((s.start_x, s.start_y), (s.end_x, s.end_y)), way[id(s)] if way is not None else (0.0, 0.0)) if mm > 1e-3]
                if all(off < 1e-6 for _mm, off in tails):
                    out.append(_Piece(layer, a, b, [(net, its, (a, b), 0.0)], gap(width)))
                    out[-1].rim = max([out[-1].rim, *(mm for mm, _off in tails)])
        return out

    def together(self, net, mate, wide=1):
        """[_Piece] of the pair's: where a straight piece of either runs beside one of the other"""
        out = []
        for one in self.singles(net, wide=wide):
            (ax, ay), length = one.a, math.dist(one.a, one.b)
            ux, uy = (one.b[0] - ax) / length, (one.b[1] - ay) / length
            for two in self.singles(mate, wide=wide):
                its = [((x - ax) * ux + (y - ay) * uy, (y - ay) * ux - (x - ax) * uy) for x, y in (two.a, two.b)]
                (s, h), (t, k) = sorted(its)
                s, t = max(s, 0.0), min(t, length)
                if two.layer != one.layer or abs(h - k) > 1e-3 or not 1e-3 < abs(h) <= BESIDE or t - s < TOGETHER \
                        or one.tracks[0][1][0].width != two.tracks[0][1][0].width:
                    continue
                at = lambda s, h=h: (ax + ux * s - uy * h / 2, ay + uy * s + ux * h / 2)                    # noqa: E731
                out.append(_Piece(one.layer, at(s), at(t), [(net, *one.tracks[0][1:3], -h / 2), (mate, *two.tracks[0][1:3], h / 2)], one.gap))
                out[-1].rim = max(out[-1].rim, one.rim, two.rim)
        return out

    @staticmethod
    def asked(piece, reach):
        """what the room is asked by of a piece"""
        return (piece.layer, piece.a, piece.b, tuple(net for net, *_rest in piece.tracks), piece.half, reach, piece.gap,
                {id(s) for _n, its, *_r in piece.tracks for s in its})

    def on(self, piece, reach, without=(), others=False):
        """(places, room to the left, to the right) of a piece, the tracks of the nets WITHOUT thought away; OTHERS: as others leave it, its own copper aside"""
        return self.room.beside(*self.asked(piece, reach), piece.rim, without, others)

    def rate(self, piece, its, unit):
        """what a mm of the bumps ITS on a piece makes a net longer by, in its UNIT: ps, less what the arms take from one another"""
        net, tracks, _ends, off = piece.tracks[0]
        if unit == 'mm':
            return self.times.per_mm(piece.layer, tracks[0].width, net) / self.per[net] if net in self.per else 1.0
        arms = 2 * len(its) - sum(meander_room.follows(a, b, piece.step) for a, b in zip(its, its[1:]))
        return self.times.rate(piece.layer, tracks[0].width, 2 * piece.step, 2 * sum(r for _x, _q, r in its) / max(arms, 1), arms, 2 * abs(off), net)

    def _past(self, net, to):
        """(the way of a net to the last of TO [{net: its two pads}], None where it is not timed there; {id of its tracks on the way to one before}; mm of
        its tracks past those)"""
        *nearer, way = [self.times.way(net, *ends[net]) for ends in to if net in ends] or [None]
        fast = {i for w in nearer if w for i in w.tracks}
        its = [p[:5] for p in way.pieces if p[0] is not None] if way else [(s, s.start_x, s.start_y, s.end_x, s.end_y) for s in self.pcb.segments if s.net_id == net]
        return way, fast, math.fsum(math.hypot(u - x, v - y) for s, x, y, u, v in its if id(s) not in fast)

    def short_of(self, net, was, lanes, to=(), alone=False):
        """what stands in the way of a net that stayed too short (ALONE: of one line of a pair, which is to get bumps of its own), as its tracks WAS were
        laid and the others stand now: {'given_mm': how much longer it has become; 'straight_mm': where a meander could stand; 'gives_mm': what the
        longest there would give in all, those it has among them, 'as_it_stands', 'without_lanes', were the tracks of the other nets to be matched, LANES, away, and 'without_tracks', were all others';
        'in_the_way': [{'net', 'what', 'mm2'}], the most ground taken first}. TO [{net: its two pads}]: of one that is timed, to the memories nearer
        by and last to the one it is too short to: only what comes after those counts"""
        nets, mm = {net, self.pairs.get(net, net)}, self._past(net, to)[2]
        now, its, keep = self.pcb.segments, [s for s in was if s.net_id in nets], (self.ways, self.fast, self.free)
        self.pcb.segments, self.free, self._runs = [s for s in now if s.net_id not in nets] + its, self.began, {}
        self.room.moved([*its, *(s for s in now if s.net_id in nets)])
        past = {n: self._past(n, to) for n in nets}
        self.ways, self.fast = {n: way for n, (way, *_rest) in past.items()}, {n: fast for n, (_way, fast, _mm) in past.items()}
        # (a pair's: the stretch its two tracks share, and what the one runs apart)
        pieces = self.together(net, self.pairs[net]) if net in self.pairs and not alone else []
        pieces += self.singles(net, {id(s) for p in pieces for _n, tracks, *_rest in p.tracks for s in tracks})
        given, taken, every = round(mm - past[net][2], 3) + 0.0, {}, frozenset(s.net_id for s in now)
        # (what it has got its ground gives, also where that stands on what another meander left over)
        gives = lambda without: round(max(given, sum(meander_room.bumps(*self.on(p, FAR_REACH, without), p.step, p.cut)[0] for p in pieces)), 2)     # noqa: E731
        for p in pieces:
            for who, mm2 in self.room.in_the_way(*self.asked(p, SHORT_REACH)).items():
                taken[who] = taken.get(who, 0.0) + mm2
        name = lambda i: self.pcb.nets[i].name if i in self.pcb.nets else ''                                 # noqa: E731
        out = {'given_mm': given, 'straight_mm': round(sum(math.dist(p.a, p.b) for p in pieces), 2),
               'gives_mm': {'as_it_stands': gives(()), 'without_lanes': gives(frozenset(lanes - nets)), 'without_tracks': gives(every - nets)},
               'in_the_way': [{'net': name(i), 'what': 'lane' if what == 'track' and i in lanes else what, 'mm2': round(mm2, 2)}
                              for (what, i), mm2 in sorted(taken.items(), key=lambda t: (-t[1], t[0]))[:NAMED]]}
        self.pcb.segments, (self.ways, self.fast, self.free), self._runs = now, keep, {}
        self.room.moved([*its, *(s for s in now if s.net_id in nets)])
        return out

    def neighbours(self, net, lanes):
        """the nets of LANES whose tracks take ground from a meander of NET"""
        mate = self.pairs.get(net)
        return {i for p in self.singles(net) for what, i in self.room.in_the_way(*self.asked(p, FAR_REACH)) if what == 'track' and i in lanes and i != mate}

    def gives(self, pieces, reach, unit):
        """what the longest meanders on the PIECES give, each by itself"""
        return sum(mm * self.rate(p, bumps, unit) for p in pieces for mm, bumps in [self.bumps(p, reach)] if bumps)

    def bumps(self, p, reach):
        """(mm, [bump]) of the longest meander on a piece, each worked out once for the ground as it is"""
        if not meander_room.fits(math.dist(p.a, p.b), p.step, p.cut):
            return 0.0, []
        t, left, right = self.on(p, reach)
        key = p.step, p.cut, t[-1], left.tobytes(), right.tobytes()
        if key not in self._bumps:
            self._bumps[key] = meander_room.bumps(t, left, right, p.step, p.cut)
        return self._bumps[key]

    def most(self, net, reach, unit, mate=None):
        """what NET could be longer by, in its UNIT, each of its pieces by itself; of a pair, as `_draw` draws it out: with its partner MATE, where both
        run apart as much as either, and what it lacks of the partner now"""
        gives = lambda pieces: self.gives(pieces, reach, unit)                                               # noqa: E731
        if mate is None:
            return gives(self.singles(net))
        both = self.together(net, mate)
        beside = {id(s) for p in both for _n, its, *_rest in p.tracks for s in its}
        less = max(0.0, self.has(mate, unit) - self.has(net, unit))
        return gives(both) + min(gives(self.singles(n, beside)) for n in (net, mate)) + (min(less, gives(self.singles(net))) if less else 0.0)

    def give(self, pieces, need, reach, unit, spare=math.inf):
        """what the net, or the pair, got longer by, in its UNIT, NEED at most and SPARE mm: meanders on the pieces that PIECES() names, one after
        another -- those on the outer layers first; of these the one that gives it in the fewest bumps, else the one that gives most"""
        done = used = 0.0
        # (what a mm of track takes of SPARE)
        takes = lambda p: self.rate(p, (), unit) if unit == 'mm' else 1.0                                    # noqa: E731
        while need - done > WORTH[unit] and spare - used > WORTH['mm']:
            best = None
            for p in pieces():
                far = min(reach, self.refused.get(p.key, reach))
                t, left, right = self.on(p, reach)
                every = its = meander_room.bumps(t, np.minimum(left, far), np.minimum(right, far), p.step, p.cut)[1]
                for _again in range(1 if unit == 'mm' else 3):
                    # (how much a mm of it is worth hangs on how many arms there are and how long they are)
                    mm, its = meander_room.just(every, min((need - done) / self.rate(p, its, unit), (spare - used) / takes(p)), p.step, p.cut) if its else (0.0, [])
                if its:
                    gain = mm * self.rate(p, its, unit)
                    enough = gain >= need - done - (1e-6 if unit == 'mm' else WORTH[unit])
                    rank = p.layer in self.inner, not enough, len(its) if enough else -gain, p.key
                    best = min(best, (rank, gain, mm, its, p)) if best else (rank, gain, mm, its, p)
            if not best:
                break
            _rank, gain, mm, its, p = best
            if unit == 'ps':
                gain, mm, its = self.exact(p, its, mm, gain, need - done, spare - used)
            # (the smallest bump there is may be more than a rule still lets it have)
            if mm * takes(p) <= spare - used + 1e-6 and self.lay(p, its):
                done, used = done + gain, used + mm * takes(p)
            else:
                self.refused[p.key] = max(r for _x, _q, r in its) / 2
        return done

    def exact(self, piece, its, mm, gain, need, spare):
        """(ps, mm, bumps): of the bumps ITS on a piece, MM long and good for some GAIN ps, as much as gives NEED, by the time that their net would take
        with them, nothing laid yet"""
        every = its
        for _again in range(4):
            ps = self.timed(piece, its)
            if ps is None or ps <= WORTH['ps'] or abs(ps - need) < WORTH['ps'] or ps < need and its is every:
                return gain if ps is None else ps, mm, its
            mm, its = meander_room.just(every, min(mm * need / ps, spare), piece.step, piece.cut)
        return self.timed(piece, its), mm, its

    def timed(self, piece, its):
        """ps that the bumps ITS on a piece make its nets later by, the middle of the two of a pair, as the signals run then; nothing is laid. None where that cannot be said"""
        nets = [net for net, *_rest in piece.tracks]
        ways = {net: self.times.redrawn(self.ways[net], was, new) for net, _layer, _width, was, new in self.drawn(piece, its)}
        if None in ways.values():
            return None
        mates = {**self.ways, **ways}
        return sum(self.times.of(way, mates.get(self.mates.get(net))) for net, way in ways.items()) / len(nets) - sum(self.has(n, 'ps') for n in nets) / len(nets)

    def bring(self, nets, goals, pieces, need, reach, arms=WIDE):
        """what the NETS, one or a pair, got longer by, NEED at most, in the unit of their GOALS: meanders on the pieces that PIECES(how wide) names, their
        ARMS the widest apart that give it (`close`: the closest), else those that give most. A net that is timed is timed anew after each, and drawn
        again where it came out later than it may be"""
        unit = goals[nets[0]].unit
        worth, best, mark = WORTH[unit], (0.0, []), self.mark()
        spare = lambda: min(goals[n].longest - self.has(n, 'mm') for n in nets)                              # noqa: E731
        # (of a pair the middle of its two tracks: a meander makes the one that turns outside a little later than the other)
        now = lambda: sum(self.has(n, unit) for n in nets) / len(nets)                                       # noqa: E731
        was, most = now(), sum(goals[n].most for n in nets) / len(nets)
        close = bool(self.close & set(nets))
        # (one that is to leave its neighbours ground takes more of it only for a good deal more)
        more = lambda: best[0] * (1.25 if close else 1.0) + worth                                            # noqa: E731
        # (the first that can give it as things stand; where none can, the one that can give most, and another only if that got less than it could)
        can = {}
        for wide in arms[::-1] if close else arms:
            can[wide] = self.gives(pieces(wide), reach, unit)
            if can[wide] >= need:
                break
        for wide in sorted(can, key=lambda wide: -min(can[wide], need)):
            if can[wide] < more():
                continue
            ask, got = need, 0.0
            for tries in range(1 if unit == 'mm' else 5):
                before, laid = got, self.give(lambda: pieces(wide), ask, reach, unit, spare())
                got = laid if unit == 'mm' else now() - was
                if laid and unit != 'mm' and was + got > most + 1e-6:
                    self.back_to(mark)
                    ask, got = need * (need / got if not before else 1.0) * 0.95 ** tries, 0.0
                elif got > need - worth or got - before < worth:
                    break
                else:
                    ask = need - got
            if got > need - 2 * worth:
                return got
            gone = self.back_to(mark)
            if got > more():
                best = got, gone
        self.again(best[1])
        return best[0]

    @staticmethod
    def drawn(piece, its):
        """[(net, layer, width, its tracks on the piece, those with the bumps ITS for them)]"""
        from kicad_parser import Segment
        line, out = meander_room.line_of(piece.a, piece.b, its, piece.step, piece.cut), []
        for net, was, (a, b), off in piece.tracks:
            way = meander_room.beside_line(line, off) if off else line
            # (a partner drawn the other way round; its own ends lie on past the stretch the two have in common)
            if (way[-1][0] - way[0][0]) * (b[0] - a[0]) + (way[-1][1] - way[0][1]) * (b[1] - a[1]) < 0:
                way = way[::-1]
            way = [a, *(way[1:-1] if len(piece.tracks) == 1 else way), b]
            way = [p for k, p in enumerate(way) if not k or math.dist(p, way[k - 1]) > 1e-6]
            new = []
            for p, q in zip(way, way[1:]):
                new.append(Segment(*p, *q, was[0].width, piece.layer, net))
                new[-1].locked = was[0].locked
            out.append((net, piece.layer, was[0].width, was, new))
        return out

    def lay(self, piece, its):
        """whether the bumps ITS are on the piece now: all that goes for its tracks is asked of the router's rules, and of the pours"""
        out, nets = self.drawn(piece, its), [net for net, *_rest in piece.tracks]
        aside = lambda s, a, b: max(abs((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) for x, y in (                    # noqa: E731
            (s.start_x, s.start_y), (s.end_x, s.end_y))) / math.dist(a, b) > 1e-6
        for k, ((net, layer, width, was, new), (_n, _w, ends, _off)) in enumerate(zip(out, piece.tracks)):
            clears = (lambda p, q: self.clears(*p, *q, layer, net, width)) if len(nets) == 1 else self.beside[k].of(
                net, nets[1 - k], layer, width, was, out[1 - k][3])
            if not all(clears((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in new if aside(s, *ends)):
                return False
        if self.coupled and nets[0] in self.pairs and self.goes_apart(out) or not self.board.lay(nets, (), out):
            return False
        self.now(out)
        for (net, _l, _w, _was, new), (_n, _i, ends, _off) in zip(out, piece.tracks):
            self._runs.pop(net, None)
            for s in new:
                if aside(s, *ends):
                    del self.free[id(s)]                # (no bump on a bump)
        self.laid.append((out, len(its), [s for *_q, new in out for s in new if id(s) in self.free], piece.gap))
        return True

    def now(self, its):
        """tracks came for others: ITS [(net, layer, width, those that went, those that came)]"""
        mm = lambda its: math.fsum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in its)        # noqa: E731
        for net, _layer, _width, was, new in its:
            self._runs.pop(net, None)
            self.added[net] += mm(new) - mm(was)
            if net in self.ways:
                self.ways[net] = self.times.redrawn(self.ways[net], was, new) or self.times.way(net, *self.ends[net])
            self.room.moved([*was, *new])

    def mark(self):
        """the board as it stands, for `back_to`"""
        pours = self.board.pours
        return (len(self.laid), dict(self.refused), dict(self.ways), self.added.copy(),
                {k: list(v) for k, v in pours._fill().items()} if pours.zones else {})

    def back_to(self, mark):
        """the board as it was at the MARK; the meanders that go, for `again`"""
        k, refused, ways, added, pieces = mark
        gone, self.refused = self.laid[k:], dict(refused)
        self.take_out(gone)
        self.ways, self.added = dict(ways), added.copy()
        self.board.pours._pieces, self.board.pours._copper = {k: list(v) for k, v in pieces.items()}, {}
        return gone

    def take_out(self, its):
        """the meanders ITS, some of `laid` in their turn, gone: what lay in their places lies there again"""
        gone = {id(e) for e in its}
        for tracks, *_rest in reversed(its):
            self._swap([(net, layer, width, new, was) for net, layer, width, was, new in reversed(tracks)], [s for *_q, was, _new in tracks for s in was])
        self.laid = [e for e in self.laid if id(e) not in gone]

    def again(self, gone):
        """the meanders that went (`back_to`, `take_out`) laid as they were"""
        for its, bumps, free, gap in gone:
            self._swap(its, free)
            self.laid.append((its, bumps, free, gap))

    def unclear(self, given):
        """those of the meanders GIVEN back (`again`) that are too near to another net's track as the board stands, as far as they still lie there: one that was drawn out when they were drawn
        may lie straight again"""
        out, there = [], {id(s) for s in self.pcb.segments}
        for entry in given:
            for k, (net, layer, width, was, new) in enumerate(entry[0]):
                other = entry[0][1 - k] if len(entry[0]) == 2 and self.pairs.get(net) == entry[0][1 - k][0] else None
                clears = self.beside[k].of(net, other[0], layer, width, was, other[4]) if other else lambda p, q: self.clears(*p, *q, layer, net, width)          # noqa: B023
                if not all(clears((s.start_x, s.start_y), (s.end_x, s.end_y)) for s in new if id(s) in there):
                    out.append(entry)
                    break
        return out

    def clear_since(self, net, before):
        """whether every track of NET that is none of those BEFORE {id} keeps its distance: `lay` asks for the bumps alone, not for the straight pieces between them"""
        return all(self.clears(s.start_x, s.start_y, s.end_x, s.end_y, s.layer, net, s.width) for s in self.pcb.segments if s.net_id == net and id(s) not in before)

    def _swap(self, its, free):
        """tracks for others and nobody asked, for all of it was so before: ITS [(net, layer, width, those that go, those that come)], FREE those of
        these that may be drawn anew"""
        for net, _layer, _width, was, new in its:
            gone = {id(s) for s in was}
            self.pcb.segments = [s for s in self.pcb.segments if id(s) not in gone] + new
            self.pcb._foreign_seg_arr_cache = None
            self.board.pours.commit(net, was, new)
            for s in was:
                self.free.pop(id(s), None)
        self.free.update((id(s), s) for s in free)
        self.now(its)

    def each(self, net, mate, goals, need, reach):
        """what both tracks of a pair got longer by where they run apart anyway, each by itself, the one as much as the other"""
        beside = {id(s) for p in self.together(net, mate) for _n, its, *_rest in p.tracks for s in its}
        mark, worth, alike = self.mark(), WORTH[goals[net].unit], max(3 * WORTH[goals[net].unit], goals[net].loose / 2)
        for _try in range(3):
            got = [self.bring((n,), goals, lambda wide, n=n: self.singles(n, beside, wide), need, reach) for n in (net, mate)]
            if abs(got[0] - got[1]) <= alike:
                return min(got)
            self.back_to(mark)
            need = min(got)
            if need <= worth:
                break
        return 0.0

    def runs(self, net):
        """[(layer, width, its corners, the tracks between two of them)] of a net's tracks that may be drawn anew, each between two fixed ends"""
        from pull_straight import own_runs
        if net not in self._runs:
            self._runs[net] = list(own_runs(self.pcb, net, self.free))
        return self._runs[net]

    def think(self, its):
        """the board as it would be with ITS [(net, layer, width, the tracks that go, those that come)], nobody asked; what `forget` takes"""
        keep = self.pcb.segments, self.ways, self.added, dict(self.free)
        gone = {id(s) for *_q, was, _new in its for s in was}
        self.ways, self.added = dict(self.ways), self.added.copy()
        self.pcb.segments, self.pcb._foreign_seg_arr_cache = [s for s in keep[0] if id(s) not in gone] + [s for *_q, new in its for s in new], None
        self.free.update((id(s), s) for *_q, new in its for s in new)
        self.now(its)
        return its, keep

    def forget(self, thought):
        its, (segments, ways, added, free) = thought
        self.pcb.segments, self.pcb._foreign_seg_arr_cache, self.ways, self.added = segments, None, ways, added
        self.free.clear()
        self.free.update(free)
        for net, _layer, _width, was, new in its:
            self._runs.pop(net, None)
            self.room.moved([*was, *new])

    def move(self, its):
        """whether ITS are laid now: no net falls apart for it, no pour is cut from a pad"""
        if not self.board.lay((), (), its):
            return False
        for *_q, was, _new in its:
            for s in was:
                self.free.pop(id(s), None)
        self.now(its)
        self.laid.append((its, 0, [s for *_q, segments in its for s in segments], 0.0))
        return True

    def goes_apart(self, its):
        """whether a pair would break a rule on how much of its way its tracks may go apart, and does not now, with the tracks that come in
        ITS [(net, layer, width, those that go, those that come)]"""
        from check_drc import _pair_rule_pass
        now, gone, broken = self.pcb.segments, {id(s) for *_q, was, _new in its for s in was}, []
        for tracks in (now, [s for s in now if id(s) not in gone] + [s for *_q, new in its for s in new]):
            self.pcb.segments, rows = tracks, []
            _pair_rule_pass(self.path, self.pcb, {its[0][0], self.pairs[its[0][0]]}, rows, True)
            broken.append(sum(r['type'] == 'diff-pair-uncoupled' for r in rows))
        self.pcb.segments = now
        return broken[1] > broken[0]


def _skew(off, limit):
    """what it costs that nets arrive OFF [ps] from their lead: the cube of what each is beyond LIMIT, for the farthest one of a group decides how fast
    its memory can run (one 30 ps beyond it weighs as much as eight that are 15)"""
    return sum(max(0.0, abs(d) - limit) ** 3 for d in off)


def _levels(times, room, leads, limit, fixed=False, just=False, aim=None, lines=None):
    """(when the LEADS of a group are to arrive, when the others are): of its arrival TIMES {net: ps}, each of which can be made later by its ROOM {net:
    ps}. The lead goes where the others can come nearest to it (_skew), then where the fewest stay more than AIM away, then with the least track.
    So do the others; but where most of them cannot come within LIMIT of the lead, it is that which has gone astray, and they go where they can all be
    together, as near to it as that is. FIXED: the lead stays; JUST: it may also come so early that a net that can go no farther is just near enough to it.
    AIM, LINES: a Group's (half of LIMIT; LIMIT). Without a lead: (None, when they are all to arrive)"""
    others, own = {n: t for n, t in times.items() if n not in leads}, [times[n] for n in leads if n in times]
    aim = limit / 2 if aim is None else aim
    # (two tracks of a pair that are far apart are brought together first)
    now = None if not own else sum(own) / len(own) if fixed or max(own) - min(own) <= (lines or limit) / 2 else max(own)
    if not others:
        return now, now
    usual = FAR_OUT * sorted(others.values())[len(others) // 2]
    drawn = lambda level: [max(t, min(t + room.get(n, 0.0), level - aim + SURE['ps'])) for n, t in others.items()]              # noqa: E731

    def cost(level):
        off = [t - level for t in drawn(level)]
        return round(_skew(off, limit)), sum(abs(d) > aim for d in off), level
    if now is None:
        return None, min({t for t in others.values() if t <= usual}, key=cost)
    most = now if fixed else now + min(room.get(n, 0.0) for n in leads if n in times)
    lead = min({now} | {min(most, t - aim) for t in others.values() if now < t - aim and now < most and t <= usual}, key=cost)
    if just and not fixed and cost(lead)[0]:
        lead = min({lead} | {t + room.get(n, 0.0) + limit - SURE['ps'] for n, t in others.items() if now < t + room.get(n, 0.0) + limit - SURE['ps'] < min(lead, most)}, key=cost)
    if 2 * sum(abs(t - lead) > limit for t in drawn(lead)) <= len(others):
        return lead, lead
    return lead, min({lead} | {t + d + aim - SURE['ps'] for n, t in others.items() for d in (0.0, room.get(n, 0.0)) if t + d < lead}, key=lambda level: (*cost(level)[:1], -level))


def _draw(tuner, goals, room, say):
    """the nets drawn out as far as their GOALS {net: _Goal} ask and the ground beside them gives, the pairs first, which find the fewest places, then the
    net with the least ROOM {net: what it could get} for what it lacks"""
    pairs, lacks = tuner.pairs, lambda n: goals[n].want - tuner.has(n, goals[n].unit)
    worth = lambda n: WORTH[goals[n].unit]                                                                   # noqa: E731
    its = {n: lacks(n) for n in goals}
    its = {n: d for n, d in its.items() if d > worth(n)}
    two = [n for n in sorted(its, key=lambda n: (-its[n], n)) if pairs.get(n) in goals]
    one = sorted(set(its) - set(two), key=lambda n: (room.get(n, 0.0) / its[n], n))
    two = [n for k, n in enumerate(two) if pairs[n] not in two[:k]]
    for every in (SHORT_REACH, FAR_REACH) if its else ():
        say(f'bumps of {every:g} mm')
        for n in ticking([*two, *one]):
            reach = FAR_REACH if n in tuner.far else every
            if tuner.lots:
                tuner.lots.begin(n)
            if n in two:
                m = pairs[n]
                both = min(max(lacks(n), lacks(m)), min(goals[i].most - tuner.has(i, goals[i].unit) for i in (n, m)) - worth(n))
                if both > worth(n):
                    got = tuner.bring((n, m), goals, lambda wide: tuner.together(n, m, wide), both, reach)
                    if both - got > 2 * worth(n):
                        tuner.each(n, m, goals, both - got, reach)
                if tuner.has(n, goals[n].unit) > tuner.has(m, goals[m].unit):
                    n, m = m, n
                # (what the one lacks of the other: no more, or the two would no longer go together)
                more = tuner.has(m, goals[m].unit) - tuner.has(n, goals[n].unit)
                more = min(lacks(n), more) if more > goals[n].loose else 0.0
            else:
                more = lacks(n)
            if more > worth(n):
                tuner.bring((n,), goals, lambda wide: tuner.singles(n, wide=wide), more, reach)


class _Wave:
    """GROUPS that are brought together at a time, those of the board's rules in mm and those of a DDR in ps, on the TUNER's board, and the PAIRS with a line in
    one of them, whose two lines are made equal before anything is drawn out to them. SAY: the progress callback"""

    def __init__(self, tuner, groups, say, pairs=()):
        self.tuner, self.say, self.twos, self.lanes = tuner, say, pairs, {n for g in groups for n in g.nets}
        self.rules = [g for g in groups if g.declared]
        self.ddr = [g for g in groups if not g.declared and sum(l is not None for l in g.lengths.values()) > 1]
        for g in groups:
            if g.declared:
                tuner.mm.update({n: l - tuner.added[n] for n, l in g.lengths.items() if l is not None})
                continue
            for n, way in g.ways.items():
                if way is not None:
                    # (on the way to a memory further on only the tracks past the nearer one)
                    tuner.fast[n] = tuner.fast.get(n, set()) | (tuner.ways[n].tracks if n in tuner.ways else set())
                    tuner.ways[n], tuner.ends[n] = way, g.ends[n]
            tuner.mates.update(g.mates)
        self.begin, tuner.close, tuner.far = {}, set(), set()

    def timed(self, g):
        """the nets of a DDR group that tracks join"""
        return [n for n in g.nets if g.ways.get(n) is not None]

    def held(self):
        """{net: (mm it has to be long, mm it may be long)} by the rules, as long as their nets are now: under a skew rule the longest net stays the
        longest, but the two tracks of a pair, held to each other alone, may be made longer together"""
        tuner, out = self.tuner, {}
        for g in self.rules:
            now = {n: tuner.has(n, 'mm') for n, l in g.lengths.items() if l is not None}
            low, high = g.window({**g.lengths, **now}) or (None, None)
            if g.kind == 'skew' and len(now) == 2 and tuner.pairs.get(next(iter(now))) in now:
                high = None
            for n in now:
                a, b = out.get(n, (0.0, math.inf))
                out[n] = max(a, low or 0.0), min(b, math.inf if high is None else high - HAIR)
        return out

    def rooms(self, held):
        """({net: mm that it could get longer by}, {net: ps}), each by itself: of the nets that a rule finds too short, and of all of a DDR's"""
        tuner, mm, ps = self.tuner, {}, {}
        for g in ticking([*self.rules, *self.ddr]):
            its, room = {n: l for n, l in g.lengths.items() if l is not None}, mm if g.declared else ps
            for n in g.apart() if g.declared else its:
                mate = tuner.pairs.get(n)
                mate = mate if mate in its else None
                room[n] = tuner.most(n, SHORT_REACH, g.unit, mate)
                if not g.declared:
                    if its[n] + room[n] < max(its.values()) - g.stay:
                        room[n] = tuner.most(n, FAR_REACH, g.unit, mate)
                    # (a rule it is held by as well: at most so much longer, and no mm of track takes more than 8 ps)
                    room[n] = min(room[n], 8.0 * max(0.0, held[n][1] - tuner.has(n, 'mm'))) if n in held else room[n]
        return mm, ps

    def _goals(self, g, held, room, leads, first=False):
        """{net: _Goal} for the LEADS of a DDR group, or for its other nets; FIRST: only as far as they are all brought before any goes on"""
        tuner, aim, alike = self.tuner, g.aim, g.lines / 2
        # (one that a rule still finds too short will be as long as that asks)
        times = {n: tuner.has(n, 'ps') + (0.0 if n in g.leads else 6.0 * max(0.0, held.get(n, (0.0,))[0] - tuner.has(n, 'mm'))) for n in self.timed(g)}
        own = [n for n in g.leads if n in times]
        lead, level = _levels(times, {n: max(0.0, room.get(n, 0.0) - times[n] + self.begin[n]) for n in times}, own, g.stay, not leads, tuner.lots is not None, g.aim, g.lines)
        longest = lambda n: held.get(n, (0.0, math.inf))[1]                                                  # noqa: E731
        if not leads:
            self.level[id(g)] = level
            if first:
                level = min(level, self.first.get(id(g), level))
            return {n: _Goal('ps', level - aim + SURE['ps'] if t < level - aim else -math.inf, level + aim, longest(n)) for n, t in times.items() if n not in own}
        near = max((times[n] for n in own), default=0.0) - min((times[n] for n in own), default=0.0) <= alike
        middle = sum(times[n] for n in own) / max(1, len(own))
        # (the two tracks of a pair stay as far from each other as they are where that is little)
        off = {n: times[n] - middle if near else 0.0 for n in own}
        return {n: _Goal('ps', lead + off[n], lead + off[n] + alike / 2, longest(n), alike) for n in own}

    def _by_rule(self, held):
        """{net: _Goal} in mm of the nets that a rule holds, and of their partners"""
        from net_queries import net_match_length
        tuner = self.tuner
        out = {n: _Goal('mm', low + min(SURE['mm'], (high - low) / 2) if tuner.has(n, 'mm') < low - 1e-6 else -math.inf, high, high) for n, (low, high) in held.items()}
        for m in [tuner.pairs[n] for n in out if out[n].want > 0 and tuner.pairs.get(n, n) not in out]:
            # (a rule that holds one track of a pair alone: the other goes with it all the same)
            tuner.mm.setdefault(m, (net_match_length(tuner.pcb, m) or 0.0) - tuner.added[m])
            out[m] = _Goal('mm')
        return out

    def undone(self):
        """what is left to do on the board as it stands: (nets out of a rule's limits; how far those of a DDR are from their lead, and from one another where
        they are not with it, _skew; how many farther than they are brought where there is ground; mm of track added)"""
        tuner, out, skew, near = self.tuner, 0, 0.0, 0
        for g in self.rules:
            g.read(tuner.pcb)
            out += len(g.apart())
        for g in self.ddr:
            times = {n: tuner.has(n, 'ps') for n in self.timed(g)}
            others = [t for n, t in times.items() if n not in g.leads]
            lead, level = g.lead(times) if any(n in times for n in g.leads) else self.level[id(g)], self.level[id(g)]
            skew += _skew((t - lead for t in others), g.stay) + (_skew((t - level for t in others), g.stay) if abs(level - lead) > g.stay else 0.0)
            near += sum(abs(t - lead) > g.aim for t in others)
        return out, round(skew), near, round(math.fsum(tuner.added[n] for n in sorted(self.lanes)), 1)

    def _learn(self, g, room, seen):
        """whether the nets of a DDR group should be brought to another level first: the one farthest behind could have come nearer by itself, so the others took
        its ground. SEEN {group: [a level that all came to, one that not all did]}"""
        tuner, level = self.tuner, self.level[id(g)]
        times = {n: tuner.has(n, 'ps') for n in self.timed(g) if n not in g.leads}
        if not times:
            return False
        last = min(times, key=lambda n: (times[n], n))
        could, was = min(level, self.begin[last] + room.get(last, 0.0)), self.first.get(id(g), level)
        if times[last] >= level - g.stay or could - times[last] < g.aim:
            return False
        low, high = seen.setdefault(id(g), [times[last], could + g.aim])
        if times[last] >= was - g.aim - 1.0:
            low = max(low, was)
        else:
            high = min(high, was)
        seen[id(g)] = low, high
        if high - low < g.aim:
            return False
        self.first[id(g)] = (low + high) / 2
        return True

    def expect(self, room):
        """({net: how far from its lead it would be left}, what that costs, _skew) of the groups in ps, with the ROOM {net: ps} beside their nets, each by itself"""
        out, cost = {}, 0.0
        for g in self.ddr:
            times = {n: self.tuner.has(n, 'ps') for n in self.timed(g)}
            leads = [n for n in g.leads if n in times]
            lead, level = _levels(times, room, leads, g.stay, just=True, aim=g.aim, lines=g.lines)
            at, lead = level - g.aim + SURE['ps'], level if lead is None else lead
            off = {n: max(t, min(t + room.get(n, 0.0), at)) - lead for n, t in times.items() if n not in leads}
            cost += _skew(off.values(), g.stay)
            out.update((n, (d, g.stay)) for n, d in off.items())
        return out, cost

    def run(self):
        """all drawn out; and where some stay out of their limits, once more with the ground shared out before and tracks aside for the nets that lack it (allot_ground). That is kept where it
        leaves less and no group worse; one that it would leave worse stays as it was drawn first, and the others are tried again around it"""
        tuner, movable, every, as_first = self.tuner, set(self.tuner.movable), self.ddr, set()
        start = tuner.mark()
        self.draw_all()
        first, laid, ground = self.state(), tuner.laid[start[0]:], None
        fine = {n for g in every for n, off in self.off(g).items() if abs(off) <= g.stay + BARELY}
        best = first, laid, []
        for _round in range(AGAIN if movable and any(out for out, *_rest in first[1].values()) else 0):
            stay = {n for g in every if id(g) in as_first for n in g.nets}
            tuner.back_to(start)
            back = [e for e in laid if all(net in stay for net, *_rest in e[0])]
            tuner.again(back)
            self.ddr, tuner.movable, tuner.close, tuner.far = [g for g in every if id(g) not in as_first], movable - stay, set(), set()
            self.first, self.begin = {}, {n: tuner.has(n, 'ps') for g in every for n in self.timed(g)}
            self.say(0, 0, 'Lengths: tracks beside the nets left short...')
            before, ground = ground, Ground(self, stay, fine, (SHORT_REACH, FAR_REACH), WORTH['ps'], SURE['ps'], BARELY, FAR_OUT)
            if before:
                ground.repeat(before)
            else:
                ground.make()
            # (the two lines of each pair made equal as in the first drawing: now, with the room that others have made beside them, on the ground that is theirs)
            twos = [q for q in self.twos if not set(q.nets) <= stay]
            ground.lend({n for q in twos for n in q.nets}, lambda: self.even_out([q for q in self.uneven(False) if q in twos]))         # noqa: B023
            self.begin = {n: tuner.has(n, 'ps') for g in every for n in self.timed(g)}
            self.draw_lots(ground)
            self.even_out([q for q in twos if q.by != 'signal'])
            self.ddr = every
            now = self.state()
            most = {id(g): g.stay for g in every}
            worse = {g for g, (out, far, _skew) in now[1].items() if out > first[1][g][0] or far > max(first[1][g][1], most[g]) + 1.0}
            if worse & as_first or len(worse | as_first) == len(every) or tuner.unclear(back):
                break
            if worse:
                as_first |= worse
                continue
            left, was = [(rules, sum(out for out, *_rest in its.values()), sum(skew for *_rest, skew in its.values())) for rules, its in (now, best[0])]
            if all(a <= b for a, b in zip(left, was)) and (left[1] < was[1] or left[2] < 0.95 * was[2]):
                best = now, tuner.laid[start[0]:], ground.aside
            break
        tuner.back_to(start)
        tuner.again(best[1])
        tuner.movable = movable
        tuner.aside += best[2]

    def state(self):
        """(nets out of a rule's limits and pairs whose two lines are too far apart, {group of a DDR: (how many of its nets are farther from their lead than they may stay, how far the farthest is, _skew)}) of the board as it stands"""
        out = {}
        for g in self.ddr:
            off = [abs(d) for d in self.off(g).values()]
            out[id(g)] = sum(d > g.stay + BARELY for d in off), max(off, default=0.0), _skew(off, g.stay)
        for g in self.rules:
            g.read(self.tuner.pcb)
        for q in self.twos:
            q.read(self.tuner.pcb, self.tuner.times)
        return sum(len(g.apart()) for g in self.rules) + sum(bool(q.apart()) for q in self.twos), out

    def off(self, g):
        """{net: ps that it comes later than the lead of its group} of a DDR's, the leads left out"""
        times = {n: self.tuner.has(n, 'ps') for n in self.timed(g)}
        lead = g.lead(times) if any(n in times for n in g.leads) else self.level[id(g)]
        return {n: t - lead for n, t in times.items() if n not in g.leads}

    def draw_lots(self, ground):
        """its nets drawn out, each with the lots of the others left alone, and those that still lack some once more in what is left then"""
        tuner, got = self.tuner, ground.got()
        say = lambda what: self.say(0, 0, f'Lengths matched anew, {what}...')                                # noqa: E731
        tuner.lots, tuner.far = ground, set(ground.groups)
        goals = lambda leads: {n: q for g in self.ddr for n, q in self._goals(g, self.held(), got, leads).items() if n in ground.groups}               # noqa: E731
        _draw(tuner, goals(True), got, say)
        led = [q for q in self.uneven(True) if set(q.nets) & set(ground.groups)]
        ground.lend({n for q in led for n in q.nets}, lambda: self.even_out(led))
        _draw(tuner, self._by_rule(self.held()), self.rooms(self.held())[0], say)
        _draw(tuner, goals(False), got, say)
        tuner.lots = None
        for q in ground.order:
            tuner.room.keep(q)
        _draw(tuner, goals(False), got, say)
        tuner.far = set()

    def draw_all(self):
        """its nets drawn out, and anew where one stayed short: with the arms of its neighbours closer, and with all brought first to where the last can come"""
        tuner, best, seen, doubt = self.tuner, None, {}, []
        self.first, self.level = {}, {}
        self.even_out(self.uneven(False))
        self.begin = {n: tuner.has(n, 'ps') for g in self.ddr for n in self.timed(g)}
        self.say(0, 0, 'Lengths: the room beside the nets...')
        mark, room = tuner.mark(), self.rooms(self.held())
        for turn in range(1, TURNS + 1):
            say = lambda what: self.say(0, 0, f'Lengths matched, {what}' + (f', turn {turn}' if turn > 1 else '') + '...')       # noqa: E731
            short = set()

            def draw(goals, room, note=True):
                _draw(tuner, goals, room, say)
                short.update(n for n, q in goals.items() if note and q.want - tuner.has(n, q.unit) > 3 * WORTH[q.unit])
            # the leads first, before anything else takes the ground beside them; then the rules; then all others
            held = self.held()
            draw({n: q for g in self.ddr for n, q in self._goals(g, held, room[1], True).items()}, room[1])
            self.even_out(self.uneven(True))
            held = self.held()
            draw(self._by_rule(held), room[0])
            if self.first:
                draw({n: q for g in self.ddr for n, q in self._goals(g, held, room[1], False, True).items()}, room[1], False)
            draw({n: q for g in self.ddr for n, q in self._goals(g, held, room[1], False).items()}, room[1])
            left = self.undone()
            # (a turn that wins less than a twentieth is the last)
            enough = best and left[0] >= best[0][0] and left[1] > 0.95 * best[0][1] and self.first
            # (nor does one count that leaves a meander too near to what lies beside it by now)
            if (not best or left < best[0]) and not tuner.unclear(doubt):
                best = left, tuner.laid[mark[0]:]
            if not short or enough or turn == TURNS:
                break
            again = [self._learn(g, room[1], seen) for g in self.ddr]
            gone = tuner.back_to(mark)
            # (these are drawn anew; all others get back what they had)
            anew = short | {m for n in sorted(short) for m in tuner.neighbours(n, self.lanes)}
            close = anew - {n for g in self.ddr for n in g.leads}
            if close <= tuner.close and not any(again):
                break
            tuner.close |= close
            tuner.far |= short
            anew |= {tuner.pairs[n] for n in anew if n in tuner.pairs}
            back = [e for e in gone if not any(net in anew for net, *_rest in e[0])]
            tuner.again(back)
            doubt = tuner.unclear(back)
        tuner.back_to(mark)
        tuner.again(best[1])
        # (the little that meanders of one line alone have left between the two)
        self.even_out([q for q in self.twos if q.by != 'signal'])

    def uneven(self, leads):
        """the pairs whose two lines are made equal on the way, as far as copper goes (two that run on different layers are for the turns to bring together, by when their signal arrives): those
        that a DDR group is timed by (LEADS), or the others, which go before all else. A STROBE IS FIRST DRAWN OUT TO ITS BITS, both its lines together, which takes the ground on either side of
        it: made equal before that, the bumps of the shorter line stood all along the stretch that the two have in common, and every bit of its byte stayed too late"""
        by = {n for g in self.ddr for n in g.leads}
        return [q for q in self.twos if not q.split() and (set(q.nets) <= by) == leads]

    def even_out(self, pairs):
        """the two lines of each of the PAIRS made equal, as far as the rules let them"""
        for q in pairs:
            q.read(self.tuner.pcb, self.tuner.times)
        _even_out(self.tuner, pairs, lambda what: self.say(0, 0, f'Lengths matched, {what}...'), self.held())


def _even_out(tuner, pairs, say, held=None):
    """the shorter line of each of the PAIRS drawn out to its partner by bumps of its own, but no net longer than a rule lets it be (HELD {net: (mm,
    mm)}); a small lack first, which finds a place where a large one would have taken it"""
    own = {frozenset(q.nets): q.limit for q in pairs if len(q.nets) == 2}
    has, worth = lambda n: tuner.has(n, 'mm'), WORTH['mm']                                                   # noqa: E731
    lacks = lambda two: has(two[1]) - has(two[0])                                                            # noqa: E731
    for q in ticking(sorted((q for q in pairs if q.apart()), key=lambda q: (len(q.nets), abs(q.longer()), q.nets))):
        q.read(tuner.pcb, tuner.times)
        if not q.apart():
            continue
        say(f'the two lines of {q.name(tuner.pcb)}')
        spare = {n: (held or {}).get(n, (0.0, math.inf))[1] - has(n) + tuner.added[n] for n in q.nets}
        # (its group measures it otherwise: all copper of a net, where a rule holds it, or its way to another part)
        before = {n: (tuner.mm.get(n), tuner.ends.get(n) if n in tuner.ways else None) for n in q.nets}
        for n in q.nets:
            tuner.mm[n], tuner.ends[n], tuner.ways[n] = q.mm[n] - tuner.added[n], q.ends.get(n), q.ways.get(n)
            if not tuner.ways[n]:
                del tuner.ways[n]
            elif q.by != 'length':
                tuner.per[n] = q.per
        # [(net of the line that is short, its partner)]; of a pair that runs on through parts in series the half that lacks most of its partner first, no
        # further than that, and the last takes what is then still missing from end to end, as far as a half that is to be equal by itself lets it; or,
        # where that does not do, the other way round
        halves = list(zip(*q.sides))
        halves = sorted(halves if math.fsum(map(lacks, halves)) > 0 else zip(*q.sides[::-1]), key=lacks, reverse=True)
        mark, best = tuner.mark(), None
        for reach, its in ((reach, its) for reach in (SHORT_REACH, FAR_REACH) for its in ([halves, halves[::-1]] if len(halves) > 1 else [halves])):
            for k, two in enumerate([*its, *its[:-1]]):
                need, over = math.fsum(map(lacks, halves)), own.get(frozenset(two), math.inf) if len(halves) > 1 else math.inf
                more = min(need, lacks(two) + (0.0 if k < len(halves) - 1 else over))
                if more > worth:
                    # (the smallest bump may give more than is missing: as far as both lines stay within what they may be apart)
                    _one_line(tuner, *two, more, min(need + q.limit, lacks(two) + over), spare[two[0]] - tuner.added[two[0]], reach)
            left, gone = abs(math.fsum(map(lacks, halves))), tuner.back_to(mark)
            if best is None or left < best[0] - worth:
                best = left, gone
            if best[0] <= q.limit - HAIR:
                break
        tuner.again(best[1])
        for n, (mm, ends) in before.items():
            tuner.per.pop(n, None)
            tuner.mm.pop(n) if mm is None else tuner.mm.update({n: mm})
            if ends and ends != q.ends.get(n):
                tuner.ways[n], tuner.ends[n] = tuner.times.way(n, *ends), ends
            elif not ends:
                tuner.ways.pop(n, None)


def _one_line(tuner, net, mate, more, most, spare, reach):
    """NET, one line of a pair, made longer by MORE mm, by MOST at most and by no more than SPARE mm of track: where it runs apart from its partner MATE,
    and only what is then still missing on the stretch that the two run side by side, to the side away from the partner"""
    pieces = tuner.singles(net, wide=0)
    if not pieces:
        return
    # (a mm of track counts for less on a layer where it takes less time)
    beside, got = {id(s) for p in tuner.together(net, mate) for _n, its, *_rest in p.tracks for s in its}, 0.0
    goals = {net: _Goal('mm', longest=tuner.has(net, 'mm') + min(spare * min(tuner.rate(p, (), 'mm') for p in pieces), most) - HAIR)}
    for but in ((beside, ()) if beside else ((),)):
        if more - got > WORTH['mm']:
            got += tuner.bring((net,), goals, lambda wide: tuner.singles(net, but, wide), more - got, reach, CLOSE)                     # noqa: B023


def _spread(tuner, nets, say):
    """ARMS THAT STAND CLOSER THAN THEY NEED DRAWN APART, once every net is drawn. In its turn a net takes the widest arms that give all it lacks on the ground there is then, and one that is to
    leave its neighbours ground the closest; by the end half of such arms have room (834 mm of them on ten boards). Asked of the single lines among NETS {net: (when its lead arrives or None, ps
    that it may be from it)}, the one whose arms take most of its delay first: its bumps go, and come again with wider arms where these give the same delay on less track, the net no farther from its
    lead than it was or may be; else as they were. No other net's track moves, and one may have its own bump by now where the net lay straight before it was drawn out: there it cannot lie straight
    again. {net: (mm of track it is shorter by, mm between its arms before, now)}"""
    out, worth, taken = {}, WORTH['ps'], lambda n: tuner.ways[n].copper - tuner.has(n, 'ps')                 # noqa: E731
    tuner.close, tuner.far, tuner.refused = set(), set(), {}
    lanes = sorted((n for n in nets if n not in tuner.pairs and tuner.ways.get(n) is not None), key=lambda n: (-taken(n), n))
    if lanes:
        say(0, 0, 'Lengths: bumps that have more room now...')
    for n in ticking(lanes):
        # (its own, but for those on the way to a memory nearer by, which the nets were matched for before)
        its = [e for e in tuner.laid if e[1] and [net for net, *_rest in e[0]] == [n] and not any(id(s) in tuner.fast.get(n, ()) for s in e[0][0][4])]
        width, gap = (its[0][0][0][2], min(e[3] for e in its)) if its else (0.0, 0.0)
        wider = [w for w in WIDE if w * width > gap + 1e-6]
        if not wider:
            continue
        was, mm, (lead, may) = tuner.has(n, 'ps'), tuner.added[n], nets[n]
        off = lambda ps: abs(ps - lead) if lead is not None else 0.0                                         # noqa: B023,E731
        may, before = max(may, off(was)) + 1e-6, {id(s) for s in tuner.pcb.segments if s.net_id == n}
        tuner.take_out(its)
        mark, need = tuner.mark(), was - tuner.has(n, 'ps')
        for w, reach in [(w, reach) for w in wider for reach in (SHORT_REACH, FAR_REACH)]:
            pieces = lambda wide: tuner.singles(n, wide=wide)                                                # noqa: B023,E731
            if tuner.gives(pieces(w), reach, 'ps') < need - worth:
                continue
            tuner.bring((n,), {n: _Goal('ps', most=was + worth)}, pieces, need, reach, (w,))
            now = tuner.has(n, 'ps')
            if abs(now - was) <= 3 * worth and off(now) <= may and tuner.added[n] < mm - WORTH['mm'] and tuner.clear_since(n, before):
                out[n] = mm - tuner.added[n], gap, w * width
                break
            tuner.back_to(mark)
        else:
            tuner.again(its)
    return out


def good_for(ps, lead):
    """[(Mb/s, Mb/s)]: at which rates of a DDR3 AMD's guide lets a net be PS from its LEAD, 'strobe' or 'clock', and what its memory has to be rated for
    there at least (ALLOWED); [] where at none"""
    return [(rate, min(m for m, most in by.items() if ps <= most)) for rate, by in ALLOWED[lead].items() if ps <= max(by.values())]


def _pairs_of_waves(pairs, waves):
    """(all pairs whose two lines are to be equally long, those that go before each of the WAVES and after them the rest): the PAIRS of pairs_on, one with a
    net in a group before the first wave that has it; and the two tracks of each strobe and clock that a group is read by, to the part that it goes to"""
    by_nets, out, led = {frozenset(q.nets): q for q in pairs}, [[] for _ in (*waves, ())], set()
    for k, g in [(k, g) for k, wave in enumerate(waves) for g in wave]:
        for a, b in g.mates.items():
            if a < b:
                q = by_nets.get(frozenset((a, b)))
                own = dict(limit=EQUAL, why=f"a memory's {g.by}", asked=False, by='time') if q is None else dict(
                    limit=q.limit, why=q.why, asked=q.asked, all_copper=q.all, by=q.by, ps=q.ps)
                out[k].append(Pair(([a], [b]), ends={n: g.ends[n] for n in (a, b)}, led=g.lines, **own))
                led.add(frozenset((a, b)))
    first = {n: k for k in range(len(waves) - 1, -1, -1) for g in waves[k] for n in g.nets}
    for nets, q in by_nets.items():
        if nets not in led:
            out[min(first.get(n, len(waves)) for n in nets)].append(q)
    return [q for its in out for q in its], out


@a_run
def match(pcb, board, given=None, tolerance=None, spoilt=None, progress_callback=None, clearance=None):
    """(the tracks of PCB, read from the file BOARD, that go; those that come for them; what was done), the tracks that the board
    GIVEN has as well left as they are. SPOILT(those that go, those that come): asked at the end, {layer} whose meanders have to go again.
    CLEARANCE: pull_straight.rules_of"""
    from design_rules import MATCHED_KINDS, say_rules
    from kicad_parser import pour_zones
    from net_queries import find_differential_pairs
    from protected_nets import read_for_pcb_data
    from pull_straight import LANES, rules_of, runs_own
    from signal_time import SignalTime
    waves, was = groups_on(pcb, board, tolerance), list(pcb.segments)
    # (all pairs; those that go before each wave, and those after the last)
    twos, its = _pairs_of_waves(pairs_on(pcb, board), waves)
    # (`held`: every track of theirs stays as it is; `spread`: what _spread did)
    said = {'groups': [], 'pairs': [], 'matched': [], 'held': False, 'tuned': 0, 'bumps': 0, 'added_mm': 0.0, 'spread': {}}
    if not any(waves) and not twos:
        return [], [], said
    with rules_said.quietly():
        config = rules_of(pcb, board, clearance)
    if config.rules is not None:
        say_rules(config.rules, met=MATCHED_KINDS)      # (but for the very rules this step is for)
    poured = {z.net_id for z in pour_zones(pcb.zones)}
    free = {id(s): s for s in runs_own(pcb, given) if s.net_id not in poured}
    pairs = {a: b for q in find_differential_pairs(pcb, ['*']).values() for a, b in ((q.p_net_id, q.n_net_id), (q.n_net_id, q.p_net_id))}
    times, say = SignalTime(pcb), progress_callback or (lambda *_a: None)
    tuner = _Tuner(pcb, board, config, free, pairs, times)
    kept = {n for n, why in read_for_pcb_data(pcb, board).items() if why not in LANES}
    # (a memory's; no pair, and no strobe or clock, also where the names do not say that two of them are one)
    tuner.movable = {n for wave in waves for g in wave for n in g.nets if not g.declared and not g.told and pcb.nets[n].name not in kept} \
        - {*pairs, *(n for wave in waves for g in wave for n in g.leads), *(n for q in twos for n in q.nets)}
    mm = lambda its: sum(math.hypot(s.end_x - s.start_x, s.end_y - s.start_y) for s in its)                 # noqa: E731
    for g in (g for wave in waves for g in wave):
        g.read(pcb, times)
    for q in (q for wave in its for q in wave):
        q.read(pcb, times)
    for k, (wave, two) in enumerate(zip([*waves, []], its)):
        for g in (*wave, *two) if k else ():
            g.read(pcb, times)
        if wave:
            _Wave(tuner, wave, say, two).run()
        else:
            _even_out(tuner, two, lambda what: say(0, 0, f'Lengths matched, {what}...'))
    # (how each net was drawn in its turn, asked once more now that all are; not a lead, nor a net that a rule holds by its mm as well)
    asked, by_rule = {}, {n for wave in waves for g in wave if g.declared for n in g.nets}
    for g in (g for wave in waves for g in wave if not g.declared):
        g.read(pcb, times)
        asked.update((n, (g.lead(), g.aim)) for n in g.nets if n not in g.leads and n not in by_rule)
    said['spread'] = {pcb.nets[n].name: [round(v, 3) for v in its] for n, its in _spread(tuner, asked, say).items()}
    old, taken = {id(s) for s in was}, None
    while taken is None or taken:
        now = {id(s) for s in pcb.segments}
        gone, new = [s for s in was if id(s) not in now], [s for s in pcb.segments if id(s) not in old]
        taken = spoilt(gone, new) if spoilt and new else set()
        pcb.segments = [s for s in pcb.segments if id(s) in old or s.layer not in taken] + [s for s in gone if s.layer in taken]
        tuner.room.moved([s for s in (*gone, *new) if s.layer in taken])
    say(0, 0, 'Lengths: what stands beside the nets left short...')
    lanes, matched, groups = {n for wave in waves for g in wave for n in g.nets} | {n for q in twos for n in q.nets}, set(), [g for wave in waves for g in wave]
    longer = collections.Counter()
    for sign, its in ((1, new), (-1, gone)):
        for s in its:
            longer[s.net_id] += sign * math.hypot(s.end_x - s.start_x, s.end_y - s.start_y)
    touched = {s.net_id for s in new}
    for k, g in [(k, g) for k, wave in enumerate(waves) for g in wave]:
        g.read(pcb, times)
        to = [h.ends for wave in waves[:k + 1] for h in wave]                   # (where nets are timed to, the memories nearer by first)
        said['groups'].append(said_of(g, pcb, lambda n: tuner.short_of(n, was, lanes, to), longer))
        aside = collections.defaultdict(dict)
        for a in tuner.aside if g.unit == 'ps' else ():
            if a.net in g.nets:
                aside[pcb.nets[a.net].name].update((pcb.nets[n].name, round(mm, 2)) for n, mm in a.who.items())
        if aside:
            said['groups'][-1]['aside'] = {n: dict(sorted(who.items(), key=lambda q: (-q[1], q[0]))) for n, who in aside.items()}
        if touched & set(g.nets):
            # (one that is too short still keeps what it got; one too long may be laid again)
            out = g.apart()
            matched |= {pcb.nets[n].name for n, l in g.lengths.items() if l is not None and (n in touched or n not in out)}
    for q in twos:
        q.read(pcb, times)
        said['pairs'].append(_said_pair(q, pcb, lambda n: tuner.short_of(n, was, lanes, [q.ends], alone=True), longer))                  # noqa: B023
        if touched & set(q.nets):
            matched |= {pcb.nets[n].name for n in q.nets}
    clocks_and_strobes(groups, said['groups'])
    ids = {id(s) for s in new}
    said.update(matched=sorted(matched), held=not any(s.net_id in lanes for s in free.values()), tuned=len(touched), bumps=sum(k for its, k, *_rest in tuner.laid if any(id(s) in ids for s in its[0][4])),
                added_mm=round(mm(new) - mm(gone), 2) + 0.0)
    return gone, new, said


def clocks_and_strobes(groups, said):
    """in what is SAID of the GROUPS: how much later than the last strobe of its memory each clock arrives"""
    for one, g in zip(said, groups):
        # (write leveling can make a strobe later, not earlier: the same guide wants no strobe's way longer than the clock's)
        if one.get('lead') and one['lead']['is'] == 'clock' and one['lead']['nets']:
            ends = {p.component_ref for pads in g.ends.values() for p in pads}
            strobes = [h.lead() for h, two in zip(groups, said) if two.get('lead') and two['lead']['is'] == 'strobe' and two['lead']['nets']
                       and h.lead() is not None and {p.component_ref for pads in h.ends.values() for p in pads} == ends]
            if strobes and g.lead() is not None:
                one['lead']['after_strobes_ps'] = round(g.lead() - max(strobes), 1)


def said_of(g, pcb, short_of=None, longer=None):
    """what is said of a group: see main's summary in docs/matched-lengths.md. SHORT_OF(net): what stands in the way of a net that stayed too short, LONGER {net: mm
    that it was made longer by}: once the group is done; without them, of a board as it is"""
    from memory_report import layers
    low, high = g.window() or (None, None)
    name, left = lambda n: pcb.nets[n].name, {}                                                              # noqa: E731
    for n, d in sorted(g.apart().items(), key=lambda t: t[1]):
        left[name(n)] = {**({'mm': round(d / g.ways[n].per_mm, 3), 'ps': round(d, 1)} if g.unit == 'ps' else {'mm': round(d, 6)}),
                         **({'given_mm': round(longer[n], 3) + 0.0, **(short_of(n) if d < 0 else {})} if short_of else {})}
    out = {'name': g.name, 'kind': g.kind, 'unit': g.unit, 'declared': g.declared, 'told': g.told, 'nets': len(g.nets),
           'open': sum(l is None for l in g.lengths.values()), 'window': [low, high],
           'apart': [len(g.apart(g.start)), len(g.apart())], 'worst': [round(g.worst(g.start), 2), round(g.worst(), 2)], 'left': left}
    if g.unit == 'ps':
        now = {n: l for n, l in g.lengths.items() if l is not None}
        lead, others = g.lead(), sorted(l for n, l in now.items() if n not in g.leads)
        own = [n for n in g.leads if n in now]
        out['lead'] = {'is': g.by, 'nets': [name(n) for n in own], 'ps': [None if v is None else round(v, 1) for v in (g.lead(g.start), lead)]}
        if short_of and own and any(l - lead > g.high for l in others):
            # (the lead would have to be made longer for these: of a pair the track that has the least left holds both)
            out['lead'].update(min((short_of(n) for n in own), key=lambda d: d['gives_mm']['as_it_stands'] - d['given_mm']))
        out['good_for'] = good_for(out['worst'][1], g.by) if own and others and not g.told else []
        much = {name(n): round(ps, 1) for n, ps in sorted(g.arms.items(), key=lambda t: -t[1]) if ps > MUCH * g.high}
        if much:
            out['arms'] = much
        if not g.told:
            # (a group told by a datasheet may be no memory: its layers, and a DDR's speeds, say nothing of it)
            out['memory'], out['layers'] = g.memory, layers(g, pcb)
        level = others[len(others) // 2] if others else lead
        by = lambda at: sum(abs(l - at) <= g.high for l in others)                                           # noqa: E731
        if out['lead']['nets'] and abs(level - lead) > g.high and by(level) > by(lead):
            # (more of its nets are with one another than with the lead: it is that which has gone astray)
            per_mm = g.ways[next(n for n in g.leads if n in now)].per_mm
            out['fault'] = {'ps': round(lead - level, 1), 'mm': round((lead - level) / per_mm, 1), 'together': by(level)}
    return out


def _said_pair(q, pcb, short_of, longer):
    """what is said of a pair once it is done: see main's summary in docs/matched-lengths.md"""
    name, now = lambda n: pcb.nets[n].name, q.longer()                                                       # noqa: E731
    both = lambda its: [None if None in (its[n] for n in side) else math.fsum(its[n] for n in side) for side in q.sides]         # noqa: E731
    out = {'name': q.name(pcb), 'why': q.why, 'asked': q.asked, 'by': q.by, 'limit': round(q.limit, 4), 'ps_per_mm': round(q.per, 2),
           'apart': [None if d is None else round(abs(d), 3) for d in (q.longer(True), now)], 'mm': [[l and round(l, 3) for l in both(its)] for its in (q.was[0], q.mm)]}
    if q.apart():
        # (what stands beside the line that is short, or, of one of several nets, beside that which could be given most)
        side = q.sides[0] if now < 0 else q.sides[1]
        out['left'] = {**max((short_of(n) for n in side), key=lambda d: d['gives_mm']['as_it_stands']), 'net': ' + '.join(map(name, side)),
                       'given_mm': round(sum(longer[n] for n in side), 3) + 0.0}
    if None not in q.was[0].values():
        two = sorted((l, k) for k, l in enumerate(both(q.was[0])))
        if two[1][0] > ROUND[0] * two[0][0] and two[1][0] - two[0][0] > ROUND[1]:
            out['round'] = {'net': ' + '.join(map(name, q.sides[two[1][1]])), 'mm': round(two[1][0], 1), 'partner_mm': round(two[0][0], 1)}
    near = q.beside()
    if near:
        out['beside'] = [round(mm, 1) for mm in near]
        out['alone'] = near[0] < ALONE[0] * near[1] and near[1] - near[0] > ALONE[1]
    if q.split(True):
        # (mm that its first line ran on a layer more than the second, below 0 the second more than the first)
        out['layers'] = {layer: round(mm, 1) for layer, mm in sorted(q.split(True).items(), key=lambda t: -abs(t[1])) if abs(mm) >= 0.05}
    return out


def opened_by_kicad(before, after):
    """{net} that KiCad's own check finds in more pieces on the board file AFTER than on BEFORE, their pours filled by KiCad; none
    where there is no KiCad to ask"""
    from kicad_oracle import links_on_the_board
    now = links_on_the_board(after)
    was = links_on_the_board(before) if now else {}
    return {net for net, k in (now or {}).items() if k > (was or {}).get(net, 0)}


def good_for_words(g):
    """what the farthest net of a DDR group of the summary leaves good, in words: by the limits for its kind of memory; those for a DDR3, and that it is not known to be one, where its nets' names
    say no kind"""
    good, kind = g['good_for'], g.get('memory', '')
    if g['open']:
        return f"{g['open']} of its nets not joined by tracks"
    if kind in LIMITS:
        source, *most, _early = LIMITS[kind]
        most = most[LEADS.index(g['lead']['is'])]
        return f"a {kind}, for whose addresses {source} has no one limit" if most is None else \
            f"{'within' if g['worst'][1] <= most else 'more than'} the {most} ps that {source} allows a {kind}"
    if not good:
        return ('' if kind else 'were it a DDR3, ') + 'more than is allowed at any speed of a DDR3 (AMD UG933)'
    return ('good for a DDR3 ' if kind else 'were it a DDR3, good ') + ('at its top speed' if g['worst'][1] <= min(ALLOWED[g['lead']['is']][1333].values()) else 'at ' + ', '.join(
        f'{rate} Mb/s with a memory rated {m}' for rate, m in good)) + ' (AMD UG933)'


def clock_first(g):
    """what is published on a clock that arrives before a strobe, for the kind of memory of a DDR group of the summary"""
    source, *_most, early = LIMITS.get(g['memory'], ('AMD UG933', 0))
    return f'{source} allows a {g["memory"]} {early} ps' if early else "AMD UG933 (table 5-9) wants its way no shorter than a strobe's, for write leveling"


def _and(its):
    return ', '.join(its[:-1]) + (' and ' if len(its) > 1 else '') + its[-1]


def line_of(g):
    """a group of the summary, in words"""
    from memory_report import layers_in_words, how_far_off
    a, b = g['apart']
    if g['unit'] == 'mm':
        low, high = g['window']
        out = f"  {'Group' if g.get('told') else 'Rule'} {g['name']}: {g['nets']} net(s)" + (
            ', not all joined by tracks: nothing to match them to' if low is None and high is None else f', {a} of them out of '
            + (f'{low:.2f} to {high:.2f} mm' if None not in (low, high) else f'{low:.2f} mm and more' if high is None else f'{high:.2f} mm and less') + (f', {b} now' if a else ''))
    else:
        lead, low, high, whose = g['lead'], *g['window'], 'Group' if g.get('told') else 'DDR group'
        if low is None or g['nets'] - g['open'] < 2:
            return f"  {whose} {g['name']}: {g['nets']} net(s), {g['open']} of them not joined by tracks: nothing to match"
        limit = (high - low) / 2
        out = f"  {whose} {g['name']}: {g['nets']} net(s), " + (
            f"{a} of them more than {limit:g} ps from " + (f"their {lead['is']}" if lead['nets'] else f"one another (no {lead['is']} among them)")
            + f", the farthest {g['worst'][0]:.0f} ps; now {b}, the farthest {g['worst'][1]:.0f} ps")
        out += (': ' + good_for_words(g) if lead['nets'] and not g.get('told') else '') + (f'; {layers_in_words(g)}' if 'layers' in g else '')
    show = lambda d: (how_far_off(d) if 'ps' in d else                                                       # noqa: E731
                      f"{abs(d['mm']):.{2 if abs(d['mm']) >= 0.01 else 6}f} too " + ('long' if d['mm'] > 0 else 'short'))
    if g['unit'] == 'ps' and lead.get('in_the_way') and not g.get('fault') and lead['gives_mm']['as_it_stands'] - lead['given_mm'] < 1:
        out += f"; no more ground for the {lead['is']}: " + ' and '.join(x['net'] or 'an area without tracks' for x in lead['in_the_way'][:2]) + ' beside it'
    left = list(g['left'].items())
    out += (': ' if g['unit'] == 'mm' else '; ') + ', '.join(f"{n} {show(d)}" + (
        ' (' + ' and '.join(x['net'] or 'an area without tracks' for x in d['in_the_way'][:2]) + ' beside it)' if d.get('in_the_way') else '')
        for n, d in left[:12]) + (f' and {len(left) - 12} more' if len(left) > 12 else '') if left else ''
    if g.get('aside'):
        out += '\n    Stepped aside: ' + '; '.join(f"for {n} {_and([f'{o} ({mm:.2f} mm)' for o, mm in who.items()])}" for n, who in g['aside'].items())
    if g.get('arms'):
        its = [f'{n} {ps:.0f} ps' for n, ps in g['arms'].items()]
        out += f"\n    Sooner than their length says, for the arms of their meanders stand close (worked out, at worst a quarter off): {', '.join(its[:12])}{f' and {len(its) - 12} more' if len(its) > 12 else ''}"
    if g.get('fault'):
        f = g['fault']
        out += (f"\n    FAULT OF THE ROUTING: the {g['lead']['is']} {' / '.join(g['lead']['nets'])} arrives {abs(f['ps']):.0f} ps ({abs(f['mm']):.1f} mm of track) "
                + ('after the middle one of its nets, which cannot all follow it' if f['ps'] > 0 else 'before the middle one of its nets and can be made no longer')
                + f"; {f['together']} of them are within {limit:g} ps of one another")
    if g['unit'] == 'ps' and not g.get('told') and lead.get('after_strobes_ps', 0) < -LIMITS.get(g['memory'], (0,))[-1]:
        out += f"\n    The clock arrives {-g['lead']['after_strobes_ps']:.0f} ps before a strobe: {clock_first(g)}"
    return out


def lines_of_pairs(pairs):
    """the pairs of the summary, in words: how many were too far apart, those that still are with what stands beside them, and those that the route laid badly"""
    if not pairs:
        return
    over = [q for q in pairs if q['apart'][0] is not None and q['apart'][0] > q['limit'] + 1e-6]
    left, unjoined = sorted((q for q in pairs if 'left' in q), key=lambda q: -q['apart'][1]), sum(None in q['apart'] for q in pairs)
    some = lambda its: ', '.join(its[:NAMED]) + (f' and {len(its) - NAMED} more' if len(its) > NAMED else '')                    # noqa: E731
    beside = lambda d: ' (' + ' and '.join(x['net'] or 'an area without tracks' for x in d['in_the_way'][:2]) + f" beside {d['net']})" if d['in_the_way'] else ''        # noqa: E731
    print(f"  Pairs: {len(pairs)} whose two lines are to be equally long ("
          + ', '.join(f'{k} {why}' for why, k in collections.Counter(q['why'] for q in pairs).most_common()) + f'), {len(over)} of them farther apart than they may be'
          + (f", the farthest {max(q['apart'][0] for q in over):.2f} mm; now {len(left)}" if over else '') + (f', {unjoined} not joined by tracks' if unjoined else '')
          + (': ' + some([f"{q['name']} {q['apart'][1]:.2f} mm{beside(q['left'])}" for q in left]) if left else ''))
    on = lambda its, sign: ' and '.join(f'{sign * mm:g} mm on {layer}' for layer, mm in its.items() if sign * mm > 0)            # noqa: E731
    for what, its in (
            ('A LONG WAY ROUND', [f"{q['round']['net']} {q['round']['mm']:g} mm where its partner takes {q['round']['partner_mm']:g}" for q in pairs if 'round' in q]),
            ('NOT SIDE BY SIDE', [f"{q['name']} only for {q['beside'][0]:g} of {q['beside'][1]:g} mm"
                                  + (f" ({on(q['layers'], 1)}, {on(q['layers'], -1)})" if 'layers' in q else '') for q in pairs if q.get('alone')])):
        if its:
            print(f'    {what}, for the route to mend: {some(its)}')


def main():
    try:
        from redo_record import record_invocation
        record_invocation()
    except Exception:                   # noqa: BLE001 -- outside a recorded run
        pass
    import argparse
    from kicad_parser import parse_kicad_pcb, pour_zones
    from memory_report import verdict
    from protected_nets import MATCHED_LANE, persist_protected_nets, pro_path_for_board, read_protected_nets
    from pull_straight import CLEARANCE_HELP, LANES, write_tracks
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('input')
    p.add_argument('output')
    p.add_argument('--given', metavar='BOARD', help='the board the run was given: a track it has as well stays as it is')
    p.add_argument('--clearance', type=float, metavar='MM', help=CLEARANCE_HELP)
    p.add_argument('--tolerance', type=float, metavar='PS',
                   help='how many ps from its strobe a net of a DDR byte lane may arrive, and an address or command from its clock; half of it is what they are '
                        f'brought to where there is ground (default: {TOLERANCE:g} from the strobe, {ADDRESSES:g} from the clock, and the addresses brought no nearer)')
    args = p.parse_args()
    if args.tolerance is not None and not args.tolerance > 0:
        p.error('--tolerance must be more than 0')
    if os.path.abspath(args.input) == os.path.abspath(args.output):
        p.error('OUT has to be another file than IN, which it is compared with')
    pcb = parse_kicad_pcb(args.input)

    def spoilt(gone, new):
        """the layers whose meanders opened a net in KiCad's fill: those its pours lie on, else all"""
        write_tracks(args.input, args.output, pcb, gone, new)
        opened = opened_by_kicad(args.input, args.output)
        laid = {s.layer for s in new} if opened else set()
        layers = {z.layer for z in pour_zones(pcb.zones) if z.net_name in opened} & laid or laid
        if layers:
            print(f"  KiCad's own fill leaves {', '.join(sorted(opened))} open: the meanders on {', '.join(sorted(layers))} go again")
        return layers
    gone, new, said = match(pcb, args.input, parse_kicad_pcb(args.given) if args.given else None, args.tolerance, spoilt,
                            progress_callback=line_callback(), clearance=args.clearance)
    if not write_tracks(args.input, args.output, pcb, gone, new):
        return 1
    if said['matched']:
        # (a lane of the bus step stays one: the lock it has from there comes off at the end, unlock_lanes)
        pro = pro_path_for_board(args.output)
        lanes = {n for n, why in read_protected_nets(pro).items() if why in (*LANES, MATCHED_LANE)}
        persist_protected_nets(pro, {n: MATCHED_LANE if n in lanes else 'length-matched' for n in said['matched']}, verbose=False)
    for g in said['groups']:
        print(line_of(g))
    lines_of_pairs(said['pairs'])
    was, now = (sum(g['apart'][k] for g in said['groups']) for k in (0, 1))
    print('  Lengths matched: ' + (f"{was} net(s) out of their group's limits, {now} now; " if said['groups'] else '')
          + ("every track of theirs is the given board's, or locked, and stays as it is" if said['held'] else
             f"{said['bumps']} bump(s) on {said['tuned']} net(s), {said['added_mm']:g} mm more track") +
          (f"; the arms of {len(said['spread'])} net(s) drawn farther apart once all was drawn, {sum(mm for mm, *_q in said['spread'].values()):.1f} mm less" if said['spread'] else '')
          if said['groups'] or said['pairs'] else
          '  No length or skew rule, no DDR memory and no fast pair here: no length to match')
    for line in verdict(said['groups'])[1]:
        print('  ' + line)
    print('JSON_SUMMARY: ' + json.dumps({k: v for k, v in said.items() if k != 'matched'}), flush=True)
    return 0


if __name__ == '__main__':
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    sys.exit(main())
