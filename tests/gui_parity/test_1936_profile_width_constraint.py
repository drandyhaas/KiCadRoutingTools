#!/usr/bin/env python3
"""#1936: the width a net is drawn at on a layer is the one KiCad would draw.

kicad-cli grades a finished track; it does not say at what width KiCad's own
router would lay one. `pcbnew` does: `PCB_TRACK.GetWidthConstraint()` asks the
rule engine of the loaded board for the minimum, the width drawn and the
maximum of that track on its layer, tuning profiles, net classes and
`.kicad_dru` rules together -- the question the interactive router asks when a
track starts.

Each case below is a small board with a track of every net on both layers.
KiCad's answer for each track must be `design_rules.DesignRules`' own: the
width drawn always, the minimum and the maximum where KiCad grades by them (a
profile alone, its severity off, sets them and grades nothing).

Python gets the answer as a bare pointer to KiCad's MINOPTMAX<int>; a first
board, whose one rule gives 0.11 / 0.22 / 0.33 mm, checks that it is read
right, so a KiCad that lays the structure out otherwise fails the test as
broken rather than as a disagreement.

Needs KiCad 10's python (pcbnew). Run under any python, it re-execs into the
first KiCad interpreter `kicad_locate.kicad_python_candidates` finds; exit 77
where there is none, or an older KiCad, which has no tuning profiles.

    python3 tests/gui_parity/test_1936_profile_width_constraint.py
"""
import contextlib
import ctypes
import io
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, 'py_router'))
sys.path.insert(0, os.path.join(REPO, 'tests', 'oracle'))
FAILS = []


def ok(cond, msg):
    print(f"  [{'ok' if cond else 'FAIL'}] {msg}")
    if not cond:
        FAILS.append(msg)


def kicad_answer(track):
    """(minimum, drawn, maximum) in mm, None where KiCad sets none: a word,
    the three numbers in nanometres, then whether each is set."""
    held = track.GetWidthConstraint()
    raw = ctypes.string_at(int(held), 20)
    held.disown()               # (python knows no way to free it, and says so each time)
    return tuple(int.from_bytes(raw[i:i + 4], 'little', signed=True) / 1e6 if raw[flag] else None
                 for i, flag in ((4, 16), (8, 17), (12, 18)))


def cases(agree):
    """(name, the project and rules) of each board."""
    def cls(name, prof='', prio=0, width=0.25):
        # (every key KiCad writes: 10.0.0 drops a class that lacks one)
        return dict(agree.DEFAULT_CLASS, name=name, track_width=width, priority=prio,
                    diff_pair_width=0.16, diff_pair_gap=0.2, tuning_profile=prof)
    single = agree._profile('P50', {'F.Cu': (0.3, 0)})
    double = agree._profile('P90', {'F.Cu': (0.14, 0.13)}, True)
    half = agree._profile('P90', {'F.Cu': (0.14, 0)}, True)
    back = agree._profile('P40', {'F.Cu': (0.4, 0), 'B.Cu': (0.41, 0)})

    def rule(text, more=''):
        return f'(rule "w" {more}(constraint track_width {text}))'
    one = dict(classes=[cls('S', 'P50')], patterns=[('A', 'S')], profiles=[single])
    pair = dict(classes=[cls('D', 'P90')], patterns=[('D_*', 'D'), ('C', 'D')], profiles=[double])
    yield 'a single-ended profile', one
    yield 'below the Board Setup minimum', dict(one, rules={'min_track_width': 0.35})
    yield 'and a rule that gives a width alone', dict(one, dru=rule('(opt 0.27mm)'))
    yield 'and a rule that gives a minimum', dict(one, dru=rule('(min 0.12mm)'))
    yield 'and a rule that gives all three', dict(
        one, dru=rule('(min 0.12mm) (opt 0.17mm) (max 0.19mm)'))
    yield 'and a rule for one layer', dict(
        one, dru=rule('(min 0.12mm) (opt 0.17mm) (max 0.19mm)', '(layer "F.Cu") '))
    yield 'a differential profile, a net in no pair among its class', pair
    yield 'a differential profile whose entry has no gap', dict(pair, profiles=[half])
    yield 'a single-ended profile on a pair', dict(pair, classes=[cls('D', 'P50')],
                                                   profiles=[single])
    yield 'two classes, the first by priority without one', dict(
        classes=[cls('H', '', 0, 0.31), cls('L', 'P50', 1, 0.32)],
        patterns=[('A', 'H'), ('A', 'L')], profiles=[single])
    yield 'two classes with one each', dict(
        classes=[cls('H', 'P50', 0, 0.31), cls('L', 'P40', 1, 0.32)],
        patterns=[('A', 'H'), ('A', 'L')], profiles=[single, back])
    yield 'one the Default class names', dict(
        classes=[cls('S', 'P50'), cls('Default', 'P40', 2147483647)],
        patterns=[('A', 'S')], profiles=[single, back])


def main():
    try:
        import pcbnew
    except Exception as e:                                     # noqa: BLE001
        from kicad_locate import kicad_python_candidates
        here = os.path.realpath(sys.executable)
        for cand in kicad_python_candidates():
            if not os.path.exists(cand) or os.path.realpath(cand) == here:
                continue
            if subprocess.run([cand, '-c', 'import pcbnew'], capture_output=True).returncode == 0:
                print(f"(re-running under KiCad's python: {cand})", flush=True)
                return subprocess.run([cand, os.path.abspath(__file__)]).returncode
        print(f"SKIP: needs KiCad's python (pcbnew), and none was found: {e}")
        return 77
    if int(pcbnew.GetBuildVersion().split('.')[0]) < 10:
        print(f"SKIP: tuning profiles came with KiCad 10, this is {pcbnew.GetBuildVersion()}")
        return 77
    import constraint_agreement as agree
    from design_rules import DesignRules
    tracks = [(5, 3 * n, 30, 3 * n, 0.2, layer, n) for n in agree.NETS for layer in ('F.Cu', 'B.Cu')]
    print(f"KiCad {pcbnew.GetBuildVersion()}: its own width for each track, and ours")
    with tempfile.TemporaryDirectory() as td:
        def answers(name, kw):
            """[(net id, layer, KiCad's answer)] and the board's DesignRules."""
            path = os.path.join(td, f"{name}.kicad_pcb")
            agree.write_board(path, segments=tracks, **kw)
            with contextlib.redirect_stdout(io.StringIO()):
                board = pcbnew.LoadBoard(path)
                rules = DesignRules.from_project(agree.pcb_data_for(path), path)
            ids = {n: i for i, n in agree.NETS.items()}
            return [(ids[t.GetNetname()], board.GetLayerName(t.GetLayer()), kicad_answer(t))
                    for t in board.GetTracks()], rules
        got, _rules = answers('known', dict(
            dru='(rule "k" (constraint track_width (min 0.11mm) (opt 0.22mm) (max 0.33mm)))'))
        assert {a for _n, _l, a in got} == {(0.11, 0.22, 0.33)}, (
            f"BROKEN TEST: KiCad's answer is not read as it stands in memory: {got[:2]}")
        for k, (name, kw) in enumerate(cases(agree)):
            got, rules = answers(f'case{k}', kw)
            off = []
            for net, layer, (lo, opt, hi) in got:
                # (the resolver sizes a member of a pair as one where it is told so)
                a = rules.item_for_net(net, 'track', layer,
                                       diff_pair='D' if agree.NETS[net][:2] == 'D_' else None)
                c = rules.resolve('track_width', a, None, layer)
                same = abs(c.opt - opt) < 1e-6
                if c.min_rule is not None or c.max is not None:
                    same = same and (c.min or 0.0, c.max) == (lo or 0.0, hi)
                if not same:
                    off.append((agree.NETS[net], layer, (lo, opt, hi), (c.min, c.opt, c.max)))
            ok(got and not off, f"{name}: {len(got)} tracks"
               + (f"; KiCad and ours differ: {off}" if off else ''))
    if FAILS:
        print(f"\nFAILED: {len(FAILS)}")
        return 1
    print("\nALL PASS")
    return 0


if __name__ == '__main__':
    sys.exit(main())
