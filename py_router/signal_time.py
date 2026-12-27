"""How long a signal takes along the copper of a net, in picoseconds.

A track takes its length times the speed of its layer at its width (impedance.get_layer_ps_per_mm), a via its barrel, a pad the way
to the die where the board gives one. Two things the length of the copper does not show:

  A MEANDER DELAYS LESS THAN ITS COPPER. In the next arm the signal runs the other way, so neighbouring arms weaken each other's
  field, and it gets through sooner. Arms one track's width apart, 0.1 mm over their plane, lose a quarter of their delay, arms two
  widths apart an eighth, arms three widths apart a sixteenth; the farther the plane, the more. (H. Johnson, "Serpentine Delays",
  EDN, 5 February 2001: "the net reduction in delay can be as great as four times the NEXT coefficient".)

  A PAIR ON AN OUTER LAYER IS FASTER THAN A SINGLE TRACK, by 2 to 6 %: its field lies between its two tracks, more of it in the air.

Both are one sum over what runs beside each piece of track (impedance.shared_field): neighbours with the current the other way take
from its inductance, those at its own voltage from its capacitance; its delay goes with the root of the product. A place the signal
passes much earlier or later than another does nothing to it: the share falls to none at 1.4 rise times of an EDGE.

Against edges sent through 105 whole meanders of coupled lines (4 to 12 arms of 1 to 16 mm, 1 to 3 widths apart, edges of 60 to 150 ps,
outer and inner layers) this is off by 2.4 % of the copper's delay, at worst by 7; a pair's speed by 1 %, at worst 3
(tests/test_signal_time.py). KiCad counts the copper alone, and so does a rule of its that is written in picoseconds.
"""
import math

import numpy as np

#: (ps) The rise time of the edges that a memory bus sends, 0 to 100 %, and in how many of them two places of a net no longer meet
EDGE, MEET = 100.0, 1.4


class Way:
    """The way of one net's signal: PIECES [(its track or None, x, y, x, y, layer, width, ps)] in turn, the ps those of the piece by itself;
    a barrel's have the layer None. DIE: ps in the two parts. BEGINS: the ps at which each piece begins, where they do not follow one another"""
    __slots__ = ('pieces', 'die', 'net', 'begins')

    def __init__(self, pieces, die=0.0, net=0, begins=None):
        self.pieces, self.die, self.net, self.begins = pieces, die, net, begins

    @property
    def tracks(self):
        """{id of the tracks it runs on}"""
        return {id(p[0]) for p in self.pieces if p[0] is not None}

    @property
    def mm(self):
        """the length of its tracks"""
        return math.fsum(math.hypot(p[3] - p[1], p[4] - p[2]) for p in self.pieces if p[5] is not None)

    @property
    def copper(self):
        """the ps of its copper: each track by itself at the speed of its layer, and its barrels, as if no track beside took from another's"""
        return math.fsum(p[7] for p in self.pieces) + self.die

    @property
    def per_mm(self):
        """ps a mm of its tracks, by themselves"""
        return math.fsum(p[7] for p in self.pieces if p[5] is not None) / max(self.mm, 1e-9)


class SignalTime:
    """The speeds of the board PCB"""

    def __init__(self, pcb):
        self.pcb, self._layer, self._speed, self._rates = pcb, {}, {}, {}

    def _params(self, layer):
        if layer not in self._layer:
            from impedance import delay_stackup, get_layer_impedance_params
            self._layer[layer] = get_layer_impedance_params(self.pcb, layer, delay_stackup(self.pcb))
        return self._layer[layer]

    def _profile(self, net):
        from tuning_profiles import net_time_profile
        return net_time_profile(self.pcb, net) if net else None

    def per_mm(self, layer, width, net=0):
        """ps a mm of a track by itself: the net's tuning profile's where it has one for the layer"""
        key = layer, round(width, 4), net
        if key not in self._speed:
            from impedance import get_layer_ps_per_mm
            own = self._profile(net)
            self._speed[key] = own and own.layer_ps_per_mm.get(layer) or get_layer_ps_per_mm(self.pcb, layer, width=width)
        return self._speed[key]

    def barrel(self, one, two, net=0):
        """ps that a barrel between the layers ONE and TWO takes"""
        return self.pcb.get_via_barrel_length(one, two) * self._barrel(one, two, net)

    def _barrel(self, one, two, net):
        key = one, two, net
        if key not in self._speed:
            from impedance import SPEED_OF_LIGHT_MM_PER_NS, get_via_barrel_epsilon_eff
            own = self._profile(net)
            self._speed[key] = own and own.via_ps_per_mm or 1000 * math.sqrt(get_via_barrel_epsilon_eff(self.pcb, one, two)) / SPEED_OF_LIGHT_MM_PER_NS
        return self._speed[key]

    def way(self, net, a, b):
        """the Way of NET from its pad A to its pad B, None where no copper joins them"""
        from net_queries import way_between
        its = way_between(self.pcb, net, a, b)
        if its is None:
            return None
        width = next((t[0].width for t in its if t[0] is not None), 0.15)
        pieces = [(s, x, y, u, v, None, 0.0, mm * self._barrel(*on, net)) if isinstance(on, tuple) else
                  (s, x, y, u, v, on, s.width if s is not None else width, mm * self.per_mm(on, s.width if s is not None else width, net))
                  for s, x, y, u, v, on, mm in its]
        # (a package's way is given in ps or in mm; the mm are those of a track between two planes)
        inner = self.pcb.board_info.copper_layers[1:-1] or self.pcb.board_info.copper_layers[:1]
        die = math.fsum(getattr(p, 'die_delay', 0.0) or (getattr(p, 'die_length', 0.0) or 0.0) * self.per_mm(inner[0], width) for p in (a, b))
        return Way(pieces, die, net)

    def in_turn(self, tracks, vias=()):
        """the Way over TRACKS of one net that nobody has put in order, without its barrels: outward from one that ends free, joined where
        they end at one point or at one of VIAS; those that are not joined follow far behind"""
        at = lambda x, y, layer: next(((v.x, v.y) for v in vias or () if math.hypot(v.x - x, v.y - y) <= v.size / 2),                   # noqa: E731
                                      (round(x, 3), round(y, 3), layer))
        ends = [(at(s.start_x, s.start_y, s.layer), at(s.end_x, s.end_y, s.layer)) for s in tracks]
        there = {}
        for k, its in enumerate(ends):
            for e in its:
                there.setdefault(e, []).append(k)
        pieces, begins, left, far = [], [], dict.fromkeys(range(len(tracks))), 0.0
        while left:
            free = next(((k, e) for k in left for e in ends[k] if len(there[e]) == 1), None)
            todo, far = [(*(free or (next(iter(left)), ends[next(iter(left))][0])), far)], far + 1e6
            while todo:
                k, e, begin = todo.pop(0)
                if k not in left:
                    continue
                del left[k]
                s, (a, b) = tracks[k], ends[k]
                xy = (s.start_x, s.start_y, s.end_x, s.end_y) if a == e else (s.end_x, s.end_y, s.start_x, s.start_y)
                ps = math.dist(xy[:2], xy[2:]) * self.per_mm(s.layer, s.width, s.net_id)
                pieces.append((s, *xy, s.layer, s.width, ps))
                begins.append(begin)
                todo += [(j, b if a == e else a, begin + ps) for j in there[b if a == e else a] if j in left]
        return Way(pieces, 0.0, 0, begins)

    def redrawn(self, way, was, new):
        """WAY with the tracks NEW, in turn, where those of WAS were: a straight piece of it drawn anew between the same two ends; None where
        the way takes only a part of it"""
        gone = {id(s) for s in was}
        at = [k for k, p in enumerate(way.pieces) if p[0] is not None and id(p[0]) in gone]
        if not at:
            return way
        first, last = way.pieces[at[0]], way.pieces[at[-1]]
        ends = [(s.start_x, s.start_y, s.end_x, s.end_y) for s in new]
        if math.dist(first[1:3], ends[0][:2]) > math.dist(first[1:3], ends[-1][2:]):
            ends, new = [(u, v, x, y) for x, y, u, v in reversed(ends)], list(reversed(new))
        its = [(s, *e, s.layer, s.width, math.dist(e[:2], e[2:]) * self.per_mm(s.layer, s.width, way.net)) for s, e in zip(new, ends)]
        if max(math.dist(first[1:3], ends[0][:2]), math.dist(last[3:5], ends[-1][2:])) > 0.03 or at[-1] - at[0] + 1 > len(at):
            return None
        return Way(way.pieces[:at[0]] + its + way.pieces[at[-1] + 1:], way.die, way.net)

    def of(self, way, mate=None):
        """ps from one end of WAY to the other; MATE: the way of its partner, if it is one track of a pair"""
        return math.fsum(self._ps(way, mate)) + way.die

    def _ps(self, way, mate=None):
        """the ps of each piece of WAY, with what runs beside it"""
        ps = np.array([p[7] for p in way.pieces])
        own, other = self._arrays(way), self._arrays(mate) if mate else {}
        for layer, its in own.items():
            p = self._params(layer)
            if p is None or p.dielectric_height <= 0:
                continue
            at, width = its[0], its[-1]
            for w in np.unique(width):
                k = width == w
                one = [a[k] for a in its]
                less = np.zeros((2, k.sum()))
                for sign, two in ((1.0, its), (-1.0, other.get(layer))):
                    if two is not None:
                        less += sign * self._beside(p, float(w), one, two)
                ps[at[k]] *= np.sqrt(np.maximum(1 + less[0], 0.05) / np.maximum(1 + less[1], 0.2))
        return ps

    def _arrays(self, way):
        """{layer: [which pieces, x, y, along x, along y, mm, ps at the beginning, ps a mm, width]} of the tracks of a way"""
        begin, out = 0.0, {}
        for k, (s, x, y, u, v, layer, width, ps) in enumerate(way.pieces):
            mm = math.hypot(u - x, v - y)
            if s is not None and mm > 1e-6:
                out.setdefault(layer, []).append((k, x, y, (u - x) / mm, (v - y) / mm, mm, way.begins[k] if way.begins else begin, ps / mm, width))
            begin += ps
        return {layer: [np.array([r[0] for r in its], int), *np.array([r[1:] for r in its]).T] for layer, its in out.items()}

    @staticmethod
    def _beside(p, width, one, two):
        """[what the tracks TWO add to the inductance of each track of ONE, to its potential], as parts of its own"""
        from impedance import shared_field
        _k, x, y, ux, uy, mm, at, rate, _w = (a[:, None] for a in one)
        _q, tx, ty, vx, vy, long, then, speed, _v = (a[None, :] for a in two)
        way = ux * vx + uy * vy
        s, aside = (tx - x) * ux + (ty - y) * uy, np.abs((ty - y) * ux - (tx - x) * uy)
        end = s + way * long
        low, high = np.maximum(np.minimum(s, end), 0.0), np.minimum(np.maximum(s, end), mm)
        near = (np.abs(way) > 0.99) & (high > low) & (aside > width / 2) & (aside < 10 * (p.dielectric_height + p.copper_thickness))
        out = np.zeros((2, near.shape[0]))
        i, j = np.nonzero(near)
        if len(i):
            # (read at four places of what the two have in common)
            on = low[i, j] + (high - low)[i, j] * np.array([1, 3, 5, 7])[:, None] / 8
            apart = np.abs(at[i, 0] + on * rate[i, 0] - then[0, j] - np.abs(on - s[i, j]) * speed[0, j])
            part = (high - low)[i, j] / mm[i, 0] * np.maximum(0.0, 1 - apart / (MEET * EDGE)).mean(0)
            magnetic, electric = shared_field(p, width, aside[i, j])
            np.add.at(out[0], i, np.sign(way[i, j]) * magnetic * part)
            np.add.at(out[1], i, electric * part)
        return out

    def rate(self, layer, width, pitch, arm, arms=8, apart=0.0, net=0):
        """ps that a mm of a meander's copper delays a signal by: ARMS arms of ARM mm, PITCH from middle to middle; APART: between the
        two tracks of a pair that is drawn in one meander"""
        arm, arms = max(round(arm, 1), 0.1), max(2, min(int(arms), 12))
        key = layer, round(width, 4), round(pitch, 4), arm, arms, round(apart, 4), net
        if key not in self._rates:
            ways, per = [], self.per_mm(layer, width, net)
            for off in (apart / 2, -apart / 2) if apart else (0.0,):
                pieces = []
                for k in range(arms):
                    # (the partner stays on the same side of the way, so to the left of an arm that goes up and to the right of one that comes down)
                    x, (y, v) = k * pitch + (off if k % 2 == 0 else -off), ((0.0, arm) if k % 2 == 0 else (arm, 0.0))
                    pieces += [(self, x, y, x, v, layer, width, arm * per)]
                    pieces += [(None, x, v, x + pitch, v, layer, width, pitch * per)] if k < arms - 1 else []
                ways.append(Way(pieces, 0.0, net))
            its = self._ps(ways[0], ways[1] if apart else None)[::2] if arms > 1 else [arm * per]
            self._rates[key] = float(sum(its)) / (arms * arm)
        return self._rates[key]
