#!/usr/bin/env python3
"""autoroute.take_up_laid: the copper a step laid for a pair it could not couple is taken up before the route step.

route_diff's single-ended fallback routes each member of a pair it could not couple on its own, one at a time, before
the route step routes the rest of the board; on an edge connector one such member ran along the finger row
just past the fingers' inner ends and sealed five fingers' only exit, which the route step could not take back. So
the chain takes that copper up and the route step routes those members with every other net. Checks, on a board
written here (the step's input: two nets with an escape stub each, a third net routed; its output: each stub
continued by a track and a via, the third net untouched):

1. the named nets lose exactly the tracks and vias the step laid, by uuid; the copper they came with stays;
2. a net not named keeps what the step laid;
3. the board is written as the chain's next board, its siblings beside it, and the choice said as a decision;
4. a step that laid the named nets nothing hands back its own board, and writes none;
5. the pair nets laid again single-ended first (autoroute.pair_step_followups) are graded on the board AFTER the
   take-up: a member whose violating copper was taken up is not laid alone after all, nor a coupled pair whose only
   violation was against that copper, while a coupled pair with a violation of its own still is;
6. a pair the step laid COUPLED, of which only pads beyond the trunk are still open (route_diff lists its nets among
   those left single-ended too, their reason 'peeled-terminals'), keeps its copper and is not on the route step's
   rip list, beside a pair the step could not couple, whose copper is taken up; a pair too short to couple has the
   fallback's copper alone and is taken up; a summary that gives no reasons takes up every net it lists.

    python3 tests/test_autoroute_take_up_laid.py
"""
import contextlib
import io
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import autoroute as AP                                        # noqa: E402
from kicad_parser import parse_kicad_pcb                      # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def seg(x1, y1, x2, y2, net, u):
    return (f'\t(segment\n\t\t(start {x1} {y1})\n\t\t(end {x2} {y2})\n\t\t(width 0.15)\n\t\t(layer "F.Cu")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def via(x, y, net, u):
    return (f'\t(via\n\t\t(at {x} {y})\n\t\t(size 0.45)\n\t\t(drill 0.2)\n\t\t(layers "F.Cu" "B.Cu")\n'
            f'\t\t(net "{net}")\n\t\t(uuid "{u}")\n\t)\n')


def board(items):
    pads = ''.join(f'\t\t(pad "{i}" smd rect (at 0 {i * 2}) (size 1 0.6) (layers "F.Cu") (net "{n}"))\n'
                   for i, n in enumerate(('A', 'B', 'C'), 1))
    return ('(kicad_pcb\n\t(version 20241229)\n\t(generator "test")\n'
            '\t(layers\n\t\t(0 "F.Cu" signal)\n\t\t(2 "B.Cu" signal)\n\t\t(25 "Edge.Cuts" user)\n\t)\n'
            '\t(net 0 "")\n\t(net 1 "A")\n\t(net 2 "B")\n\t(net 3 "C")\n'
            '\t(gr_rect\n\t\t(start 0 0)\n\t\t(end 40 30)\n\t\t(stroke\n\t\t\t(width 0.1)\n\t\t)\n'
            '\t\t(layer "Edge.Cuts")\n\t)\n'
            '\t(footprint "t:u"\n\t\t(layer "F.Cu")\n\t\t(at 5 5)\n'
            '\t\t(property "Reference" "U1"\n\t\t\t(at 0 0)\n\t\t\t(layer "F.SilkS")\n\t\t)\n' + pads + '\t)\n'
            + ''.join(items) + ')\n')


class Ch:
    def __init__(self, work, drc=None, cur=None):
        self.work, self.n, self.said = work, 3, []
        self.drc, self.cur = drc or {}, cur

    def accept(self, out):
        if out:
            self.cur = out

    def drc_nets(self, b):
        return set(self.drc.get(os.path.basename(b), ()))

    def end_step(self):
        pass

    def decide(self, tag, kept, why, **kw):
        self.said.append((tag, kept, why, kw))


def main():
    stubs = [seg(5, 7, 6, 7, 'A', 'a0'), seg(5, 9, 6, 9, 'B', 'b0'), seg(5, 11, 20, 11, 'C', 'c0')]
    laid = [seg(6, 7, 15, 7, 'A', 'a1'), via(15, 7, 'A', 'a2'), seg(6, 9, 15, 9, 'B', 'b1'), via(15, 9, 'B', 'b2'),
            seg(20, 11, 25, 11, 'C', 'c1')]
    with tempfile.TemporaryDirectory() as td:
        before, after = os.path.join(td, 'in.kicad_pcb'), os.path.join(td, 'pairs.kicad_pcb')
        open(before, 'w').write(board(stubs))
        open(after, 'w').write(board(stubs + laid))
        open(after[:-len('.kicad_pcb')] + '.kicad_pro', 'w').write('{}')
        ch = Ch(td)
        with contextlib.redirect_stdout(io.StringIO()):
            out = AP.take_up_laid(ch, before, after, ['A', 'B'], 'diffpairs_uncoupled', 'diffpairs')
            p = parse_kicad_pcb(out)
        ids = {n.name: i for i, n in p.nets.items()}
        uu = {x.uuid for x in list(p.segments) + list(p.vias)}
        expect(out != after and os.path.basename(out) == 'step04_diffpairs_uncoupled.kicad_pcb',
               f"a new board, the chain's next ({os.path.basename(out)})")
        expect(os.path.exists(out[:-len('.kicad_pcb')] + '.kicad_pro'), "...its project beside it")
        expect({'a0', 'b0'} <= uu and not {'a1', 'a2', 'b1', 'b2'} & uu,
               f"the named nets keep the copper they came with and lose what the step laid ({sorted(uu)})")
        expect({'c0', 'c1'} <= uu, "a net not named keeps what the step laid")
        expect(len([s for s in p.segments if s.net_id == ids['A']]) == 1
               and not [v for v in p.vias if v.net_id in (ids['A'], ids['B'])], "...counted on the parsed board")
        # (a decision is the PAIR step's: the Autorouter tab puts a decision on the row of its tag, and no row is
        # named for the take-up's own step file)
        expect(ch.said and ch.said[0][0] == 'diffpairs' and ch.said[0][3].get('step') == 'diffpairs_uncoupled'
               and ch.said[0][3].get('nets') == ['A', 'B'] and '2 track(s), 2 via(s)' in ch.said[0][2],
               f"said as the pair step's decision ({ch.said and ch.said[0][:1] + ch.said[0][2:3]})")
        ch2 = Ch(td)
        with contextlib.redirect_stdout(io.StringIO()):
            same = AP.take_up_laid(ch2, after, after, ['A', 'B'], 'diffpairs_uncoupled', 'diffpairs')
        expect(same == after and not ch2.said, "a step that laid the named nets nothing: its own board, no decision")
        # 5. A and B are the members the pair step could not couple; C is a coupled pair net. On the step's own board
        # A's laid track violates C; the take-up removes it.
        a = {'globs': {'A': '/A', 'B': '/B', 'C': '/C'}, 'pair_nets': ['A', 'B', 'C']}
        summ = {'single_ended_followup_nets': ['A', 'B']}
        for taken_drc, want, what in (
                ((), [], "a violation only the taken-up copper made: nothing laid again first"),
                (('C',), ['C'], "a coupled pair's own violation, still there after the take-up: laid again")):
            ch5 = Ch(td, drc={'pairs.kicad_pcb': ('A', 'C'),
                              'step04_diffpairs_uncoupled.kicad_pcb': taken_drc}, cur=after)
            with contextlib.redirect_stdout(io.StringIO()):
                rip, reroute = AP.pair_step_followups(ch5, a, before, after, summ, set())
            expect(rip == ['/A', '/B'] and reroute == want
                   and os.path.basename(ch5.cur) == 'step04_diffpairs_uncoupled.kicad_pcb'
                   and ch5.said[-1][0] == 'diffpairs' and ch5.said[-1][3].get('reroute') == want,
                   f"{what} (rip {rip}, reroute {reroute})")
        # 6. A is a net of a pair laid coupled, a pad of it beyond the trunk still open; B of one the step could not
        # couple.
        both = {'single_ended_followup_nets': ['A', 'B']}
        for reasons, stays, what in (
                ({'A': 'peeled-terminals', 'B': 'coupled-route-failed'}, {'A'},
                 "a pair laid coupled with pads still to join keeps its copper, off the rip list"),
                ({'A': 'peeled-terminals', 'B': 'peeled-terminals'}, {'A', 'B'},
                 "nothing but such pairs: the step's own board goes on, and nothing may be ripped"),
                ({'A': 'electrically-short', 'B': 'no-escape-path'}, set(),
                 "a pair too short to couple has the fallback's copper alone: taken up"),
                (None, set(), "a summary without the reasons: every net it lists is taken up")):
            ch6 = Ch(td, cur=after)
            with contextlib.redirect_stdout(io.StringIO()):
                rip, reroute = AP.pair_step_followups(
                    ch6, a, before, after, dict(both, **({'single_ended_followup_reasons': reasons} if reasons else {})),
                    set())
                p = parse_kicad_pcb(ch6.cur)
            uu = {x.uuid for x in list(p.segments) + list(p.vias)}
            kept = {n for n, u in (('A', {'a1', 'a2'}), ('B', {'b1', 'b2'})) if u <= uu}
            gone = {n for n, u in (('A', {'a1', 'a2'}), ('B', {'b1', 'b2'})) if not u & uu}
            expect(kept == stays and gone == {'A', 'B'} - stays and {'a0', 'b0', 'c0', 'c1'} <= uu
                   and rip == [a['globs'][n] for n in ('A', 'B') if n not in stays] and reroute == []
                   and (ch6.cur == after) == (stays == {'A', 'B'}),
                   f"{what} (kept {sorted(kept)}, rip {rip})")
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: autoroute takes up the copper the pair step laid for a pair it could not couple")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
