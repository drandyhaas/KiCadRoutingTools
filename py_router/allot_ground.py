"""Who is made longer where: the ground beside the nets shared out before any is drawn, and tracks that step aside for a net that lacks it.

`Ground` goes through the nets of a wave (match_lengths) in the turn they are drawn in. Each gets the ground that the meander it needs stands on, its lot, and the next one finds it
taken. Who still lacks ground then asks for more: the tracks beside one of its straight pieces step aside (step_aside), each with the ground that is its own as far as there is room
beyond the last of them, or nearer to each other where there is not. That is done only where all together come nearer to their leads for it, nobody who was near enough is thrown out,
and nobody comes later than the last of his group does now; and it is said who stepped aside for whom, and how far."""
import collections
import math
from types import SimpleNamespace

import numpy as np

import meander_room
from step_aside import SLOPE, step_aside, tidy

#: how many ways to make room are judged for a net, and how often others step aside for the same one
TRIES, ASKS = 3, 3
#: after how many asks in a row that won less than a twentieth nobody is asked any more
VAIN = 3
#: (mm) By how much, and how often, a rectangle is made shorter at the end where the tracks round it cannot come down
SHORTER, TIMES = 0.15, 3


def far_from(was, new):
    """how far (mm) the tracks NEW lie at most from where WAS lay"""
    from geometry_utils import point_to_segment_distance
    return max(min(point_to_segment_distance(x, y, s.start_x, s.start_y, s.end_x, s.end_y) for s in was) for t in new for x, y in ((t.start_x, t.start_y), (t.end_x, t.end_y)))


class Ground:
    def __init__(self, wave, stay, fine, reaches, worth, sure, close, far_out):
        self.wave, self.tuner, self.room = wave, wave.tuner, wave.tuner.room
        self.reaches, self.reach, self.worth, self.sure, self.close, self._timed = reaches, reaches[-1], worth, sure, close, {}
        self.lots, self.level, self.last, self.aside = {}, {}, {}, []
        self.held = wave.held()
        self.leads = {n for g in wave.ddr for n in g.leads}
        for g in wave.ddr:
            times = sorted(self.tuner.has(n, 'ps') for n in wave.timed(g))
            self.last[id(g)] = max(t for t in times if t <= far_out * times[len(times) // 2])
        self.fine = fine            # (the nets that the first drawing brought near enough: none is to be farther off now)
        # (none of the nets STAY: they are drawn already)
        self.groups = collections.defaultdict(list)
        for g in wave.ddr:
            for n in wave.timed(g):
                if n not in stay:
                    self.groups[n].append(g)
        self.groups = dict(self.groups)
        self.movable = self.tuner.movable & set(self.groups)
        # (as they are drawn: the leads first, then those that a rule finds too short, pairs before single nets, then who has the least ground for what it lacks)
        self.ruled = {n for n in self.groups if n in self.held and self.held[n][0] > self.tuner.has(n, 'mm')}
        alone, parties = wave.rooms(self.held)[1], sorted({self.party(n) for n in self.groups})
        self.level = {id(g): self.last[id(g)] for g in wave.ddr}
        lack = {q: max(self.needs(q).values()) for q in parties}
        self.order = sorted(parties, key=lambda q: (q[0] not in self.leads, self.ruled.isdisjoint(q), len(q) == 1, -lack[q] if len(q) > 1 else min(alone.get(n, 0.0) for n in q) / max(lack[q], 0.1), q))

    def party(self, n):
        """a net, or it and its partner in a pair"""
        mate = self.tuner.pairs.get(n)
        return tuple(sorted((n, mate))) if mate in self.groups else (n,)

    def needs(self, q):
        """{net: how many ps later it is to arrive} of a party: a lead half the limit before the last net of its group, any other as long before the lead"""
        has, aim = self.tuner.has, lambda n, g: (self.last if n in g.leads else self.level)[id(g)] - g.high / 2 + (0.0 if n in g.leads else self.sure)
        out = {n: max(0.0, *(aim(n, g) - has(n, 'ps') for g in self.groups[n])) for n in q if n in self.groups}
        # (a rule may ask for more, and lets none get longer than it says: a mm of track takes 5 to 8 ps)
        out = {n: max(ps, 7.0 * (self.held[n][0] - has(n, 'mm'))) if n in self.ruled else ps for n, ps in out.items()}
        return {n: min(ps, 5.0 * max(0.0, self.held[n][1] - has(n, 'mm'))) if n in self.held else ps for n, ps in out.items()}

    # ---- lots

    def give(self, q, reach):
        """the party its lot, of the ground that no other has, bumps of REACH at most"""
        tuner, needs, its = self.tuner, self.needs(q), []
        self.room.keep(q)
        if len(q) == 1:
            got = {q[0]: self.take(q, tuner.singles(q[0]), needs[q[0]], its, reach)}
        else:
            # (as `_draw` does: what both lack where they run together, then by each where they run apart, as much as either; and what the earlier one lacks of the other, anywhere)
            both, least = tuner.together(*q), min(needs.values())
            beside = {id(s) for p in both for _n, tracks, *_rest in p.tracks for s in tracks}
            two = self.take(q, both, least, its, reach)
            # (no more for the one than for the other: what it does not need may be the other's ground)
            low, high, k, best = 0.0, least - two, len(its), ()
            each = high
            while each > self.worth and high - low > 3 * self.worth:
                del its[k:]
                self.keep(q, its)
                got = min(self.take(q, tuner.singles(n, beside), each, its, reach) for n in q)
                if got >= each - self.worth:
                    low, best = each, its[k:]
                    if each == least - two:
                        break
                else:
                    high = each
                each = max((low + high) / 2, min(got, high - self.worth) if not best else 0.0)
            its[k:] = best
            self.keep(q, its)
            two += low
            got = {n: two + (self.take(q, tuner.singles(n), needs[n] - least, its, reach) if needs[n] - least > self.worth else 0.0) for n in q}
        self.lots[q] = SimpleNamespace(got=got, its=its, blocks=[(p.layer, self.corners(p, b)) for p, bumps in its for b in self.blocks(p, bumps)])

    def take(self, q, pieces, need, its, reach):
        """what the longest meanders on the PIECES give of NEED ps, on the outer layers first, the one that gives it in the fewest bumps, else the one that gives most; ITS: those taken"""
        used = {p.key for p, _bumps in its}
        tuner, done, pieces, found = self.tuner, 0.0, [p for p in pieces if p.key not in used], {}
        while need - done > self.worth and pieces:
            best = None
            for p in pieces:
                if p.key not in found:
                    found[p.key] = tuner.bumps(p, reach)
                mm, bumps = found[p.key]
                if not bumps:
                    continue
                rate = tuner.rate(p, bumps, 'ps')
                enough = mm * rate >= need - done
                if enough:
                    mm, bumps = meander_room.just(bumps, (need - done) / rate, p.step, p.cut)
                rank = p.layer in tuner.inner, not enough, len(bumps) if enough else -mm * rate, p.key
                best = min(best, (rank, mm * tuner.rate(p, bumps, 'ps'), bumps, p), key=lambda b: b[0]) if best else (rank, mm * rate, bumps, p)
            if not best:
                break
            _rank, ps, bumps, p = best
            # (as the signals run then: what a mm is worth hangs on the tracks near by)
            key = p.key, p.step, tuple(bumps), tuple(id(tuner.ways[n]) for n, *_rest in p.tracks)
            if key not in self._timed:
                self._timed[key] = tuner.timed(p, bumps), [tuner.ways[n] for n, *_rest in p.tracks]
            done += ps if self._timed[key][0] is None else self._timed[key][0]
            pieces.remove(p)
            its.append((p, bumps))
            self.keep(q, its)
            # (what it takes is no longer there for its own other pieces near by)
            far = 2 * reach + 2 * p.half + p.gap
            for o in pieces:
                if o.layer == p.layer and all(min(o.a[k], o.b[k]) - far < max(p.a[k], p.b[k]) and max(o.a[k], o.b[k]) + far > min(p.a[k], p.b[k]) for k in (0, 1)):
                    found.pop(o.key, None)
        return done

    @staticmethod
    def corners(p, bump):
        """the four corners of the ground of one BUMP on a piece, or of a block of them, the two on the piece first"""
        (x, side, r, wide), long = (*bump, 2 * p.step)[:4], math.dist(p.a, p.b)
        ux, uy = (p.b[0] - p.a[0]) / long, (p.b[1] - p.a[1]) / long
        return [(p.a[0] + ux * s - uy * h, p.a[1] + uy * s + ux * h) for s, h in ((x, 0.0), (x + wide, 0.0), (x + wide, side * r), (x, side * r))]

    def keep(self, q, its):
        self.room.keep(q, [(p.layer, p.half, p.key, [self.corners(p, b) for b in self.blocks(p, bumps)]) for p, bumps in its])

    @staticmethod
    def blocks(p, bumps):
        """[(from, side, how far it reaches, how long)] of the BUMPS on a piece, those as one that nothing goes between: on the same side, an arms' distance apart and equally far"""
        out = []
        for side in (1, -1):
            for x, q, r in bumps:
                if q != side:
                    continue
                if out and out[-1][1] == side and abs(out[-1][2] - r) < 0.02 and x - out[-1][0] - out[-1][3] < 2 * p.step + 1e-6:
                    out[-1] = out[-1][0], side, max(out[-1][2], r), x + 2 * p.step - out[-1][0]
                else:
                    out.append((x, side, r, 2 * p.step))
        return out

    def begin(self, n):
        """the party of the net N is going to be drawn: its lot is there for it"""
        self.room.keep(self.party(n))

    def lend(self, nets, draw):
        """the lots of the NETS free for what DRAW draws on them, and shared out to them anew after it"""
        its = {self.party(n) for n in nets if n in self.groups}
        for q in its:
            self.room.keep(q)
        draw()
        if its:
            self.share(its)

    def share(self, parties=None):
        """the ground shared out anew among PARTIES (all), the leads first, and where these come to another time among all the nets of their group; what `unshare` takes"""
        was, level = dict(self.lots), dict(self.level)
        its = set(self.order if parties is None else parties)
        for q in its:
            self.room.keep(q)
        self.pass_on([q for q in self.order if q in its and q[0] in self.leads])
        for g in self.wave.ddr:
            own = [self.tuner.has(n, 'ps') + (self.lots[self.party(n)].got[n] if n in self.groups else 0.0) for n in g.leads if g.ways.get(n) is not None]
            at = sum(own) / len(own) if own else self.last[id(g)]
            if abs(at - self.level[id(g)]) > 0.5 or parties is None:
                self.level[id(g)] = at
                more = {self.party(n) for n in self.wave.timed(g) if n in self.groups} - its
                its |= {q for q in more if q[0] not in self.leads}
                for q in more:
                    if q[0] not in self.leads:
                        self.room.keep(q)
        self.pass_on([q for q in self.order if q in its and q[0] not in self.leads])
        return its, was, level

    def pass_on(self, parties):
        """PARTIES their lots, one after another: with bumps of the short reach all of them first, then with the far one who still lacks some"""
        for reach in self.reaches:
            for q in parties:
                if reach == self.reaches[0] or max(ps - self.lots[q].got[n] for n, ps in self.needs(q).items()) > self.worth:
                    self.give(q, reach)

    def unshare(self, shared):
        its, self.lots, self.level = shared
        for q in its:
            self.keep(q, self.lots[q].its)

    def got(self):
        """{net: ps that its lot makes it longer by}"""
        return {n: ps for lot in self.lots.values() for n, ps in lot.got.items()}

    # ---- the tracks beside

    def lines(self, layer):
        """[(net, its width, its corners, its tracks)] of all on LAYER that may step aside, each a way between two fixed ends"""
        return [(net, width, list(ends), list(tracks)) for net in sorted(self.movable) for on, width, ends, tracks in self.tuner.runs(net) if on == layer]

    def asks(self, a, b, layer):
        """mm between the tracks of two nets"""
        return self.room.apart(a, b, layer) + meander_room.SPARE

    def depths(self, p, nets):
        """{(net, side of the piece P): how deep its lot is on the far side of its track, and on the near side}, place by place along P, of the nets that may step aside but NETS"""
        long, (ax, ay) = math.dist(p.a, p.b), p.a
        (ux, uy), at, out = ((p.b[0] - ax) / long, (p.b[1] - ay) / long), np.linspace(0.0, long, max(2, round(long / meander_room.STEP) + 1)), {}
        for q, lot in self.lots.items():
            if q[0] in nets or q[0] not in self.movable:
                continue
            for layer, ends in lot.blocks:
                if layer != p.layer:
                    continue
                s, h = [(x - ax) * ux + (y - ay) * uy for x, y in ends], [(y - ay) * ux - (x - ax) * uy for x, y in ends]
                if max(s) < 0 or min(s) > long:
                    continue
                base, tip = (h[0] + h[1]) / 2, (h[2] + h[3]) / 2
                row = out.setdefault((q[0], int(base < 0)), np.zeros((2, len(at))))[int(abs(tip) < abs(base) or tip * base < 0)]
                on = (at >= min(s) - 1e-9) & (at <= max(s) + 1e-9)
                row[on] = np.maximum(row[on], abs(tip - base))
        return at, out

    def beside(self, p, nets, lacks):
        """[(ps gained at most of what it LACKS, minus how far how many come for it, a place)]: a place is (the piece P, from, to, (how deep the ground is to be to its left, to its right)),
        ground that comes free where the tracks beside it move out with their lots"""
        tuner, out = self.tuner, []
        at, *two = tuner.on(p, self.reach)
        mm, bumps = tuner.bumps(p, self.reach)
        rate, total = tuner.rate(p, bumps or [(0.0, 1, 4 * p.step)] * 4, 'ps'), sum(r for *_x, r in bumps) or 1.0
        long, others = math.dist(p.a, p.b), frozenset(self.movable - set(nets))
        (ux, uy), free, own = ((p.b[0] - p.a[0]) / long, (p.b[1] - p.a[1]) / long), tuner.on(p, 4 * self.reach, others, True)[1:], tuner.on(p, self.reach, others)[1:]
        # (all that lies between it and what stays, each at its pitch and with its lot; {(net, side): how deep that is}, and [(side, where it lies there, how high, its line, pitch, width, net)])
        deeps = self.depths(p, nets)[1]
        lots, near = {k: rows.sum(axis=0) for k, rows in deeps.items()}, {k: rows[1] for k, rows in deeps.items()}
        takes, count, lines, none = [np.zeros(len(at)) for _q in two], [np.zeros(len(at)) for _q in two], [], np.zeros(len(at))
        for net, width, ends, _tracks in self.lines(p.layer):
            if net in nets:
                continue
            line, pitch = [((x - p.a[0]) * ux + (y - p.a[1]) * uy, (y - p.a[1]) * ux - (x - p.a[0]) * uy) for x, y in ends], width + self.asks(nets[0], net, p.layer)
            high = [np.full(len(at), np.inf), np.full(len(at), np.inf)]
            for (s0, h0), (s1, h1) in zip(line, line[1:]):
                if s1 < s0:
                    s0, h0, s1, h1 = s1, h1, s0, h0
                on = (at >= s0 - 1e-9) & (at < s1 - 1e-9)
                if s1 - s0 > 1e-6 and on.any():
                    h = h0 + (h1 - h0) * (at - s0) / (s1 - s0)
                    for q, sign in enumerate((1, -1)):
                        by = on & (sign * h > 0) & (sign * h < free[q] + p.half + pitch)
                        takes[q] += np.where(by, pitch, 0.0)
                        count[q] += by
                        high[q] = np.where(by, np.minimum(high[q], sign * h), high[q])
            lines += [(q, h, line, pitch, width, net) for q, h in enumerate(high)]
        for (_net, side), deep in lots.items():
            takes[side] += deep
        # (the tracks come down again at 45 degrees beyond the ends of the rectangle: what stands there counts as well, the less the farther off)
        off = np.abs(at[:, None] - at[None, :])
        most = [(np.maximum(f - take, 0.0)[:, None] + np.maximum(0.0, off - SLOPE * (p.half + f)[:, None])).min(axis=0) for f, take in zip(free, takes)]
        for q, h, line, pitch, width, net in lines:
            if np.isfinite(h).any():
                # (none farther than it may get later: a track that goes D aside and comes back is longer by 2 x 0.41 D)
                under = sum((np.where(o < h, w + lots.get((n, q), none), 0.0) for r, o, _line, w, _w, n in lines if r == q and o is not h), near.get((net, q), none))
                most[q] = np.minimum(most[q], np.where(np.isfinite(h), np.maximum(0.0, h - p.half - pitch + width / 2 - under) + self.spare(net) / (2 * SLOPE), np.inf))
            for s, high in {line[0], line[-1]} if q == 0 else ():
                # (up to the end of a track there is what the others leave that pass between it and the piece)
                side, high, under = int(high < 0), abs(high), sum(w for r, _h, its, w, _w, _n in lines if r == 0 and its is not line and any(
                    min(a, b) <= s <= max(a, b) and a != b and 0 < (u + (v - u) * (s - a) / (b - a)) * (1 if high > 0 else -1) < abs(high) for (a, u), (b, v) in zip(its, its[1:])))
                if high > p.half + pitch - width / 2 - 1e-6:
                    most[side] = np.minimum(most[side], max(0.0, high - p.half - pitch + width / 2 - under) + np.maximum(0.0, np.abs(at - s) - SLOPE * high))
        most = [np.maximum(now, np.minimum(mine, f)) for now, mine, f in zip(two, own, most)]
        marks = np.linspace(0.0, long, min(25, max(2, round(long / (2 * p.step)) + 1)))
        for i, s0 in enumerate(marks):
            for s1 in marks[i + 1:]:
                k = int((s1 - s0 - 2 * p.cut) / (2 * p.step) + 1e-6)        # (bumps, one side after the other)
                on = (at >= s0 - 1e-9) & (at <= s1 + 1e-9)
                if k < 1 or not on.any():
                    continue
                corners, now, can = (k + 1) * meander_room.CUT * p.cut, [float(f[on].min()) for f in two], [float(f[on].min()) for f in most]
                # (the bumps that stand there now go for them; no deeper than it is long)
                gone = mm * sum(r for x, _q, r in bumps if x + 2 * p.step > s0 + 1e-6 and x < s1 - 1e-6) / total
                deep = min((gone + lacks / rate + corners) / k, sum(can), s1 - s0)
                gain, more = k * deep - corners - gone, deep - sum(now)
                if gain * rate <= 3 * self.worth or more <= 1e-3:
                    continue
                # (more ground first on the side where fewer have to give way)
                reach, moves = list(now), 0.0
                for q in sorted((0, 1), key=lambda q: (float(count[q][on].max()), -can[q])):                 # noqa: B023
                    step = max(0.0, min(can[q] - reach[q], more))
                    reach[q], more, moves = reach[q] + step, more - step, moves + step * float(count[q][on].max())
                out.append((min(gain * rate, lacks), -moves, (p, float(s0), float(s1), tuple(reach))))
        return out

    def spare(self, n):
        """how many mm longer the net N may get before it would be the last of its group, or too long for a rule"""
        return max(0.0, min([(self.last[id(g)] - self.tuner.has(n, 'ps')) / 6.0 for g in self.groups[n]] + ([self.held[n][1] - self.tuner.has(n, 'mm')] if n in self.held else [])))

    def places(self, q, lacks):
        """[[place]] beside the straight pieces of a party that LACKS so many ps, the best first; of a pair one beside the way that its tracks share, or one beside each where they run apart"""
        tuner, best = self.tuner, lambda its: sorted(its, key=lambda o: (-round(o[0]), -o[1]))                   # noqa: E731
        if len(q) == 1:
            return [[place] for _gain, _moves, place in best(o for p in tuner.singles(q[0]) for o in self.beside(p, q, lacks))]
        both = tuner.together(*q)
        beside = {id(s) for p in both for _n, its, *_rest in p.tracks for s in its}
        alone = [tuner.singles(n, beside) for n in q]
        out = [(gain, moves, [place]) for p in both for gain, moves, place in self.beside(p, q, lacks)]
        # (the one that has more ground, or arrives later, needs so much less)
        has = [tuner.gives(its, self.reach, 'ps') + tuner.has(n, 'ps') for its, n in zip(alone, q)]
        spare = [h - min(has) for h in has]
        one, two = [best(o for p in its for o in self.beside(p, q, lacks - more))[:3] if lacks > more + self.worth else [] for its, more in zip(alone, spare)]
        out += [(min(a[0] + spare[0], b[0] + spare[1]), a[1] + b[1], [x for x in (a[2], b[2]) if x]) for a in one or [(0.0, 0.0, None)] for b in two or [(0.0, 0.0, None)]
                if min(a[0] + spare[0], b[0] + spare[1]) > 3 * self.worth]
        return [its for _gain, _moves, its in best(out)]

    def push(self, p, s0, s1, deep, left):
        """[(net, layer, width, the tracks that go, those that come)] for the tracks beside the piece P to go round a rectangle from S0 to S1, DEEP to its LEFT or right, with their lots;
        where one of them cannot, or not by the router's rules, how far along the piece that is; None where nobody is in the way. Nothing is laid"""
        from geometry_utils import point_to_segment_distance, segment_to_segment_distance_seg as segment_to_segment_distance
        long, sign, nets = math.dist(p.a, p.b), 1 if left else -1, {n for n, *_rest in p.tracks}
        ux, uy = (p.b[0] - p.a[0]) / long, (p.b[1] - p.a[1]) / long
        there = lambda x, y: ((x - p.a[0]) * ux + (y - p.a[1]) * uy, sign * ((y - p.a[1]) * ux - (x - p.a[0]) * uy))              # noqa: E731
        back = lambda s, h: (round(p.a[0] + ux * s - sign * uy * h, 6), round(p.a[1] + uy * s + sign * ux * h, 6))              # noqa: E731
        lines = {k: (net, width, [there(*e) for e in ends], ends, tracks) for k, (net, width, ends, tracks) in enumerate(self.lines(p.layer)) if net not in nets}
        at, deeps = self.depths(p, nets)
        on, none = (at >= s0 - 0.3) & (at <= s1 + 0.3), np.zeros((2, len(at)))

        def lot(inner, outer):
            """mm between two of the tracks, or the stretch and one, that are their lots"""
            a, b = none[0] if inner is None else deeps.get((lines[inner][0], int(not left)), none)[0], deeps.get((lines[outer][0], int(not left)), none)[1]
            return float((a + b)[on].max())
        asks = lambda a, b: self.asks(a, b, p.layer)                                                          # noqa: E731
        new = step_aside({k: v[:3] for k, v in lines.items()}, s0, s1, deep, p.half, lambda net: max(asks(n, net) for n in nets), asks, lot)
        if new == {}:
            return None
        if not isinstance(new, dict):
            return new
        its = []
        for k, line in new.items():
            net, width, _line, ends, tracks = lines[k]
            its.append(self.anew(net, p.layer, width, [s for q in tracks for s in q], [ends[0], *(back(*q) for q in line[1:-1]), ends[-1]]))
        # (by the room's rules, which are the router's, the others where they are going to lie: what stays on its old line has not come nearer to anybody)
        gone, new = {id(s) for *_q, was, _new in its for s in was}, []
        for net, layer, _w, was, segments in its:
            for s in segments:
                if not any(point_to_segment_distance(s.start_x, s.start_y, o.start_x, o.start_y, o.end_x, o.end_y) < 1e-5
                           and point_to_segment_distance(s.end_x, s.end_y, o.start_x, o.start_y, o.end_x, o.end_y) < 1e-5 for o in was):
                    new.append((net, s))
        for net, s in new:
            a, b = (s.start_x, s.start_y), (s.end_x, s.end_y)
            if self.room.touched(p.layer, a, b, net, s.width / 2, gone) or any(
                    n != net and segment_to_segment_distance(s, o) < (s.width + o.width) / 2 + self.room.apart(net, n, p.layer) - 1e-6 for n, _l, _w, _was, others in its for o in others):
                return there((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)[0]
        return its

    def clear(self, its):
        """whether the tracks that come in ITS, all of them there at once, are clear of all else by the router's own check"""
        pcb, gone = self.tuner.pcb, {id(s) for *_q, was, _new in its for s in was}
        before = pcb.segments
        pcb.segments, pcb._foreign_seg_arr_cache = [s for s in before if id(s) not in gone] + [s for *_q, segments in its for s in segments], None
        good = all(self.tuner.clears(s.start_x, s.start_y, s.end_x, s.end_y, layer, net, s.width) for net, layer, _w, _was, segments in its for s in segments)
        pcb.segments, pcb._foreign_seg_arr_cache = before, None
        return good

    def anew(self, net, layer, width, was, way):
        """(net, layer, width, the tracks WAS, those that lie along WAY for them), each as wide as the one it lies on, WIDTH where it lies on none"""
        from geometry_utils import point_to_segment_distance
        from kicad_parser import Segment
        on_it = lambda q, s: point_to_segment_distance(*q, s.start_x, s.start_y, s.end_x, s.end_y) < 1e-5            # noqa: E731
        segments = [Segment(*a, *b, next((s.width for s in was if on_it(a, s) and on_it(b, s)), width), layer, net) for a, b in self.split(way, was) if math.dist(a, b) > 1e-6]
        for s in segments:
            s.locked = was[0].locked
        return net, layer, width, was, segments

    @staticmethod
    def split(way, was):
        """[(from, to)] of the straight pieces of WAY, cut where the tracks WAS change their width on it"""
        from geometry_utils import point_to_segment_distance
        at, widths = lambda x, y: (round(x, 3), round(y, 3)), collections.defaultdict(set)                       # noqa: E731
        for s in was:
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                widths[at(x, y)].add(s.width)
        seams, out = [q for s in was for q in ((s.start_x, s.start_y), (s.end_x, s.end_y)) if len(widths[at(*q)]) > 1], []
        for a, b in zip(way, way[1:]):
            on = sorted({(math.dist(a, q), q) for q in seams if point_to_segment_distance(*q, *a, *b) < 1e-6 and 1e-6 < math.dist(a, q) < math.dist(a, b) - 1e-6})
            points = [a, *(q for _d, q in on), b]
            out += zip(points, points[1:])
        return out

    # ---- who asks, and what is done for him

    def pushed(self, places, refused):
        """[what `forget` takes] of the tracks gone round the rectangles PLACES one after another, on the board as it is thought to be; None where one cannot, and nothing is changed then.
        REFUSED [(piece, side, from, to, deep)]: what could not be before, nor can be any larger"""
        tuner, out = self.tuner, []
        for p, s0, s1, deep in places:
            at, *two = tuner.on(p, self.reach)
            for q, f in enumerate(two):
                if deep[q] <= float(f[(at >= s0 - 1e-9) & (at <= s1 + 1e-9)].min()) + 1e-3:
                    continue
                its, a, b = 0.0, s0, s1
                for _time in range(TIMES):
                    if any(o[:2] == (p.key, q) and a <= o[2] + 1e-6 and b >= o[3] - 1e-6 and deep[q] >= o[4] - 1e-6 for o in refused):
                        its = 0.0
                    else:
                        its = self.push(p, a, b, deep[q], q == 0)
                        if isinstance(its, list):
                            break
                        if its is None:
                            break
                        refused.append((p.key, q, a, b, deep[q]))
                    # (shorter where they could not come down)
                    a, b = (a + SHORTER, b) if its < (a + b) / 2 else (a, b - SHORTER)
                    if b - a < 2 * p.step + 2 * p.cut:
                        break
                if not isinstance(its, list):
                    for one in reversed(out):
                        tuner.forget(one)
                    return None
                out.append(tuner.think(its))
        return out

    def judge(self):
        """({net: how far off it will be, and may be}, (how many are not near enough that were, what it all costs)) with the lots as they are"""
        off, cost = self.wave.expect(self.got())
        return off, (sum(abs(d) > h + self.close for n, (d, h) in off.items() if n in self.fine), cost)

    def lacking(self, off):
        """[(whose turn is first, party, ps it lacks)]: the leads that some net would come too late for, and the nets that would come too early"""
        out, got = [], self.got()
        for q in self.order:
            lack = max(ps - got[n] for n, ps in self.needs(q).items())
            late = lambda n: any(off[m][0] > g.high / 2 + 0.5 for g in self.groups[n] for m in self.wave.timed(g) if m in off)       # noqa: E731
            early = lambda n: n in off and off[n][0] < 1.0 - off[n][1] / 2                                   # noqa: E731
            if lack > 3 * self.worth and (any(late(n) for n in q if n in self.leads) or any(early(n) for n in q if n not in self.leads)):
                out.append((q[0] not in self.leads, -lack, q))
        return [(q, -less) for _lead, less, q in sorted(out)]

    def near(self, its):
        """the parties that have a track near one of those that move in ITS"""
        boxes = [(layer, min(min(s.start_x, s.end_x) for s in s_) - 3.0, min(min(s.start_y, s.end_y) for s in s_) - 3.0, max(max(s.start_x, s.end_x) for s in s_) + 3.0,
                  max(max(s.start_y, s.end_y) for s in s_) + 3.0) for _net, layer, _w, was, new in its for s_ in [[*was, *new]]]
        return {self.party(n) for n in {s.net_id for s in self.tuner.pcb.segments if s.net_id in self.groups and any(
            s.layer == layer and min(s.start_x, s.end_x) < x1 and max(s.start_x, s.end_x) > x0 and min(s.start_y, s.end_y) < y1 and max(s.start_y, s.end_y) > y0
            for layer, x0, y0, x1, y1 in boxes)}}

    def plans(self, q, lacks):
        """[(what it leaves, a number, [its])] of the steps aside for the party Q, which LACKS so many ps, that leave less than none does and throw nobody out (`thrown`), the best first.
        The board and the lots are as before"""
        tuner, (off0, (_out, cost0)), got, good = self.tuner, self.judge(), self.got(), []
        ideal = self.wave.expect({**got, **{n: got[n] + lacks for n in q}})[1]
        if ideal >= cost0 - 1:
            return good
        least, judged, refused = lambda: min((o[0] for o in good), default=math.inf), [], []                 # noqa: E731
        # (its own lot goes for what it asks)
        self.room.keep(q)
        for places in self.places(q, lacks):
            if len(judged) == TRIES or len(refused) >= 8 * TRIES or least() <= ideal + 0.1 * (cost0 - ideal):
                break
            if any(self.alike(places, o) for o in judged):
                continue
            thoughts = self.pushed(places, refused)
            if thoughts is None:
                continue
            judged.append(places)
            self.tried = True
            moves = [one for one, _keep in thoughts]
            # (nobody comes later now than the last of his group did, or is longer than a rule lets him)
            late = any(tuner.has(n, 'ps') > self.last[id(g)] + 1e-6 for its in moves for n, *_rest in its for g in self.groups[n]) \
                or any(tuner.has(n, 'mm') > self.held[n][1] for its in moves for n, *_rest in its if n in self.held)
            if not late:
                shared = self.share(self.near([i for its in moves for i in its]) | {q})
                off, (_out, cost) = self.judge()
                if cost < cost0 - 1 and not self.thrown(off0, off):
                    good.append((cost, len(good), moves))
                self.unshare(shared)
            for one in reversed(thoughts):
                tuner.forget(one)
            self.room.keep(q)
        self.keep(q, self.lots[q].its)
        return sorted(good, key=lambda o: o[:2])

    def thrown(self, was, off):
        """{net} of those that were near enough by WAS {net: (how far off it is, and may be)} and are not by OFF, but for a group that has fewer nets out than before and its farthest one nearer"""
        far, out = lambda q: abs(q[0]) > q[1] + self.close, set()                                            # noqa: E731
        for g in self.wave.ddr:
            its = [n for n in self.wave.timed(g) if n in off]
            gone = {n for n in its if far(off[n]) and not far(was[n])}
            if gone and not (sum(far(off[n]) for n in its) < sum(far(was[n]) for n in its) and max(abs(off[n][0]) for n in its) < max(abs(was[n][0]) for n in its)):
                out |= gone
        return out

    def ask(self, q, lacks):
        """whether tracks stepped aside for a party that LACKS so many ps"""
        tuner = self.tuner
        for _cost, _k, moves in self.plans(q, lacks):
            # (the pours and the nets themselves are asked now, of the one that is taken)
            mark = tuner.mark()
            if all(self.clear(its) and tuner.move(its) for its in moves):
                self.aside.append(SimpleNamespace(net=q[0], who={n for its in moves for n, *_rest in its}, moves=moves))
                self.share(self.near([i for its in moves for i in its]) | {q})
                return True
            tuner.back_to(mark)
        return False

    @staticmethod
    def alike(one, two):
        """whether two lists of places are all but the same"""
        return len(one) == len(two) and all(p.key == q.key and abs(s0 - t0) + abs(s1 - t1) < 0.2 * (t1 - t0) for (p, s0, s1, _d), (q, t0, t1, _e) in zip(one, two))

    def make(self):
        """the ground shared out, and tracks aside for those that lack it, the leads first, then who lacks most; ASIDE [the NET it was for, WHO {net: mm at most}, the MOVES]"""
        lay = self.as_it_lies()
        self.share()
        # (a few large moves bring nearly all there is to gain)
        asked, vain = collections.Counter(), 0
        while vain < VAIN:
            off, cost = self.judge()
            todo = [(q, lack) for q, lack in self.lacking(off) if asked[q] < ASKS] if any(cost) else []
            if not todo:
                break
            (q, lack), self.tried = todo[0], False
            asked[q] = asked[q] + 1 if self.ask(q, lack) else ASKS
            if self.tried:
                now = self.judge()[1]
                vain = 0 if now[0] < cost[0] or now[1] < 0.95 * cost[1] else vain + 1
        self.no_points(lay)
        self.measure(lay)

    def repeat(self, other):
        """the ground shared out as OTHER, an earlier one, did it, the same tracks aside but for those of nets that are drawn already, as far as it goes without them"""
        lay, self.order = self.as_it_lies(), [q for q in other.order if q[0] in self.groups]
        for a in other.aside:
            there, mark = {id(s) for s in self.tuner.pcb.segments}, self.tuner.mark()
            if a.net not in self.groups or not a.who.keys() <= self.movable or not all(id(s) in there for s in a.moves[0][0][3]):
                continue
            if all(all(id(s) in {id(o) for o in self.tuner.pcb.segments} for *_q, was, _new in its for s in was) and self.clear(its) and self.tuner.move(its) for its in a.moves):
                self.aside.append(a)
            else:
                self.tuner.back_to(mark)
        self.share()
        self.no_points(lay)
        self.measure(lay)

    def no_points(self, lay):
        """a track that went round two places one after the other comes back between them at 45 degrees, nearer to where it LAY, only to go aside again at once: that point is cut off where the way
        straight across is clear of all else; and again, for the next track in may follow then"""
        from geometry_utils import point_to_segment_distance
        nets, moved, on = sorted({n for a in self.aside for n in a.who}), [], True
        off = lambda net, layer, x, y: min((point_to_segment_distance(x, y, s.start_x, s.start_y, s.end_x, s.end_y) for s in lay[net] if s.layer == layer), default=0.0)     # noqa: E731
        while on:
            on = False
            for net in nets:
                for layer, width, ends, tracks in self.tuner.runs(net):
                    for k, (a, b, c) in enumerate(zip(ends, ends[1:], ends[2:])):
                        one, two = math.dist(a, b), math.dist(b, c)
                        if abs((b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1])) > 1e-3 * one * two or max(off(net, layer, *e) for e in (a, c)) < 1e-3:
                            continue
                        back = min(one, two)
                        p, q = (tuple(round(v + (w - v) * back / far, 6) for v, w in zip(b, e)) for e, far in ((a, one), (c, two)))
                        if off(net, layer, *b) > off(net, layer, (p[0] + q[0]) / 2, (p[1] + q[1]) / 2) - 1e-3 or not self.tuner.clears(*p, *q, layer, net, width):
                            continue
                        its = [self.anew(net, layer, width, [s for t in tracks for s in t], tidy([*ends[:k + 1], p, q, *ends[k + 2:]]))]
                        if self.tuner.move(its):
                            moved, on = moved + its, True
                            break
                    if on:
                        break
        if moved:
            self.share(self.near(moved))

    def as_it_lies(self):
        return {n: [s for s in self.tuner.pcb.segments if s.net_id == n] for n in self.movable}

    def measure(self, lay):
        """how far each that stepped aside lies in the end from where it LAY {net: its tracks}"""
        now = self.as_it_lies()
        for a in self.aside:
            a.who = {n: far_from(lay[n], now[n]) for n in a.who}
