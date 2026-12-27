#!/usr/bin/env python3
"""The plugin's Fanout tab says which custom rules a fan-out does not hold, in
each fan-out of a session, as the command line does (#2291).

A session runs many steps in one process, and what one step had said the next
did not say again. In strict mode (KICAD_RULES_STRICT=1) it was worse: the
first fan-out was refused, by a SystemExit that ended the tab's worker without
a word, and the second one on the same board laid its copper.

The real FanoutTab of a headless RoutingDialog, on the 64-ball board of
tests/fixture_rule_area_bga.py with a track ban by net class:

  1. two fan-outs of one session each name the ban in the log, once, with the
     line the command line prints on the same board and sizes;
  2. in strict mode both are refused: the tab shows the refusal, applies
     nothing, and is ready for the next run;
  3. the Route, Differential and Planes tabs end a refused run as a failed
     step, for a rule no step holds: such a run used to wait for a worker that
     had gone.

Needs KiCad python (wx + pcbnew); skips without it. About a minute.

Run:  python3 tests/gui_parity/test_2291_fanout_rules_gui.py
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile

os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path[:0] = [os.path.join(REPO, 'py_router')]

BAN = '''(rule "ban" (condition "A.NetClass == 'GRP_A' && A.Layer == 'B.Cu'") (constraint disallow track))\n'''
#: a condition no step reads: every step names the rule, and strict mode refuses it
UNREAD = '''(rule "unread" (condition "A.Thermal_Relief_Gap == '1mm'") (constraint clearance (min 0.5mm)))\n'''


FAILS = []


def ok(what, cond, detail=''):
    print(('  ok   ' if cond else '  FAIL ') + what + ('' if cond else f' -- {detail}'))
    if not cond:
        FAILS.append(what)


class Session:
    """A headless dialog on one board, and what its tabs log and show."""

    def __init__(self, pcbnew, path):
        import wx
        from kicad_parser import build_pcb_data_from_board
        from kicad_routing_plugin import swig_gui
        board = pcbnew.LoadBoard(path)
        pcbnew.GetBoard = lambda: board
        self.pcb = build_pcb_data_from_board(board)
        self.dialog = swig_gui.RoutingDialog(None, self.pcb, path)
        self.log, self.shown, self.applied = [], [], []
        self.tab = self.dialog.fanout_tab
        self.tab.append_log = self.log.append
        self.tab._apply_fanout_results = lambda tracks, vias, **kw: self.applied.append((tracks, vias))
        wx.MessageBox = lambda *a, **k: (self.shown.append(str(a[0])), wx.OK)[1]

    def fan_out(self):
        """(the log, what a message box showed, the copper handed to the applier)"""
        from wx_pump import run_until
        for got in (self.log, self.shown, self.applied):
            got.clear()
        fp = self.pcb.footprints['U1']
        self.tab._run_bga_fanout(fp, sorted({p.net_name for p in fp.pads if p.net_id}),
                                 self.tab.bga_options.get_config())
        ended = run_until(lambda: not getattr(self.tab, '_running', False), 300)
        return ended, ''.join(self.log), list(self.shown), list(self.applied)


def report(text):
    return [ln.strip() for ln in text.splitlines() if re.match(r"\s*\.kicad_dru rule 'ban': NOT honoured", ln)]


def command_line(path, kwargs):
    """What the engine says on the board as the command line reads it."""
    from bga_fanout import generate_bga_fanout
    from kicad_parser import parse_kicad_pcb
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        pcb = parse_kicad_pcb(path)
        generate_bga_fanout(pcb.footprints['U1'], pcb, **kwargs)
    return report(out.getvalue())


def main():
    try:
        import wx
        import pcbnew
    except ImportError as e:
        from headless_plan import reexec_into_kicad
        reexec_into_kicad(__file__)
        print(f"SKIP: needs KiCad's python (pcbnew + wx), and none was found: {e}")
        return 77
    sys.path[:0] = [REPO, os.path.join(REPO, 'py_tools'), os.path.join(REPO, 'tests')]
    import bga_fanout
    import fixture_rule_area_bga as fx
    app = wx.App(False)  # noqa: F841
    wx.Log.SetActiveTarget(wx.LogStderr())
    os.environ.pop('KICAD_RULES_STRICT', None)
    with tempfile.TemporaryDirectory() as td:
        path = fx.write(td, 'ban', BAN)
        seen, real = {}, bga_fanout.generate_bga_fanout

        def spy(footprint, pcb, **kwargs):
            seen.update({k: v for k, v in kwargs.items() if k not in ('progress_callback', 'cancel_check')})
            return real(footprint, pcb, **kwargs)
        bga_fanout.generate_bga_fanout = spy
        s = Session(pcbnew, path)
        try:
            print('1. two fan-outs of one session')
            runs = [s.fan_out() for _k in range(2)]
            for k, (ended, log, shown, applied) in enumerate(runs, 1):
                ok(f'fan-out {k}: names the ban once, and hands over its copper',
                   ended and len(report(log)) == 1 and applied and applied[0][0] and not shown,
                   f'{len(report(log))} line(s), shown {shown}, {len(applied)} result(s)')
            bga_fanout.generate_bga_fanout = real
            cli = command_line(path, dict(seen))
            ok("with the command line's own line", cli and all(report(r[1]) == cli for r in runs),
               f'{cli} / {[report(r[1]) for r in runs]}')
            print('2. the same in strict mode')
            os.environ['KICAD_RULES_STRICT'] = '1'
            for k in (1, 2):
                ended, log, shown, applied = s.fan_out()
                ok(f'fan-out {k}: refused, and the tab shows why',
                   ended and any('RULE GUARD (KICAD_RULES_STRICT)' in t and "'ban'" in t for t in shown) and not applied
                   and s.tab.fanout_btn.IsEnabled(), f'ended {ended}, shown {shown}, {len(applied)} result(s)')
        finally:
            bga_fanout.generate_bga_fanout = real
            s.dialog.Destroy()
        print('3. the other tabs end a refused run')
        steps = {
            'route': dict(action='route', nets=['A00', 'A01'], params={}),
            'route_diff': dict(action='route_diff', nets=['DP_P', 'DP_N'], params={}),
            'route_planes': dict(action='route_planes', params={}, assignments=[{'nets': ['A00'], 'layer': 'In1.Cu'}]),
        }
        for name, step in steps.items():
            board = fx.write(td, f'unread_{name}', UNREAD)
            if name == 'route_diff':
                with open(board, encoding='utf-8') as fh:
                    text = fh.read()
                with open(board, 'w', encoding='utf-8') as fh:
                    fh.write(text.replace('"A00"', '"DP_P"').replace('"A01"', '"DP_N"'))
            plan = os.path.join(td, f'{name}.json')
            with open(plan, 'w', encoding='utf-8') as fh:
                json.dump({'steps': [step]}, fh)
            ends = {}
            for strict in ('0', '1'):
                r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'run_plan.py'), board,
                                    plan, '-o', os.path.join(td, f'{name}_{strict}.kicad_pcb'), '--timeout', '90'],
                                   env=dict(os.environ, KICAD_RULES_STRICT=strict), capture_output=True, text=True,
                                   encoding='utf-8', errors='replace', timeout=300)
                ends[strict] = r.stdout + r.stderr
            ok(f'{name}: done without strict mode', 'stopped early' not in ends['0'], ends['0'][-300:])
            ok(f'{name}: with it, a step its tab says it could not do, and not one that never ends',
               'stopped early' in ends['1'] and 'reported no result' in ends['1'], ends['1'][-300:])
    print('PASS' if not FAILS else f'FAILED ({len(FAILS)}): ' + '; '.join(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
