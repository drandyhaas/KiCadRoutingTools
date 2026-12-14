#!/usr/bin/env python3
"""The QFN fan-out's DEFAULT METHOD on both fronts: the Fanout tab's in-process fanout against the CLI's engine call.

qfn_fanout's default method is `auto` (qfn_fanout/lattice_method.py, DEFAULT_METHOD): the part's lattice on a board
with a copper layer between its outer two, the stub fanout on a board without one. The QFN panel has no method
control, so the tab passes method=None and the engine resolves it, as it resolves the CLI's omitted --method. This gate
drives the REAL FanoutTab (a headless RoutingDialog; only the apply to the live board is stopped) on a generated
four-layer QFN bench (tests/stress/qfn_synth/synth_qfn.py, a 0.5 mm QFN-64, saved once by pcbnew so both fronts read
one file) and replays the tab's own captured kwargs through the text-parsed engine:

  1. the tab hands the engine no method and the KICAD_QFN_METHOD knob is unset: both fronts take the default
  2. both fronts lay the part by the lattice (lattice_method.LAST_PARTS: path 'lattice', every lane out)
  3. the same copper on both: tracks (ends, net, layer, width) and vias (place, net, size, drill), the same failed nets
  4. the copper carries vias (a surface stub fan lays none), so the gate compares a lattice, not a stub run
  5. a .kicad_dru clearance rule (an item-type rule, `A.Type == 'Via' && B.Type == 'Track'`, at the step's clearance
     and half a track more) beside the same board: both fronts read it (the engine's lattice_method.PairRules, off
     the board's own path), lay the lanes it names again at its value (clearance 'class'), and lay the same copper,
     copper the rule moved off the run without it
  6. THE TAB SHOWS THE LATTICE AT WORK (lattice_method's PROGRESS): while the worker lays the part, the tab's status line
     and bar move -- many label changes, each the part's lattice saying where it is (its preparation, its starts, its
     lanes), the bar set to a rising value (never falling while the run lasts), and no stretch of the run with neither
     moving longer than a third of it

Its stub-fanout sibling is test_fanout_rotated_gui.py (the stub fanout's local frame on a rotated part).

Needs KiCad python (wx + pcbnew); re-execs into it like its siblings and exits 77 with a SKIP: reason without one.
About a minute.

Run:  python3 tests/gui_parity/test_qfn_lattice_method_gui.py [--keep DIR]
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

# The real dialog builds about_tab, whose wxEXPAND|wxALIGN_* sizer flags trip a fatal assert on wx debug builds. Must
# be set before wx is imported.
os.environ.setdefault('WXSUPPRESS_SIZER_FLAGS_CHECK', '1')

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SYNTH = os.path.join(REPO, 'tests', 'stress', 'qfn_synth', 'synth_qfn.py')
RUN_TIMEOUT = 900
FAILS = []


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}: {name}" + (f" -- {detail}" if detail and not ok else ''), flush=True)
    if not ok:
        FAILS.append(name)
    return bool(ok)


def _reexec_into_kicad():
    sys.path.insert(0, os.path.join(REPO, 'py_router'))
    from kicad_locate import kicad_python_candidates
    for cand in kicad_python_candidates():
        if not cand or cand == sys.executable or not os.path.exists(cand):
            continue
        if subprocess.run([cand, '-c', 'import pcbnew, wx'], capture_output=True).returncode == 0:
            sys.exit(subprocess.run([cand, os.path.abspath(__file__)] + sys.argv[1:]).returncode)
    print("SKIP: no python with pcbnew + wx found (this gate needs KiCad's)")
    sys.exit(77)


def _arg(flag):
    return sys.argv[sys.argv.index(flag) + 1] if flag in sys.argv else None


def _tracks_key(tracks):
    return sorted((round(t['start'][0], 6), round(t['start'][1], 6), round(t['end'][0], 6), round(t['end'][1], 6),
                   t['net_id'], t['layer'], round(t['width'], 6)) for t in tracks)


def _vias_key(vias):
    return sorted((round(v['x'], 6), round(v['y'], 6), v.get('net_id'), round(v.get('size') or 0.0, 6),
                   round(v.get('drill') or 0.0, 6)) for v in vias)


def run_gui(pcbnew, src, ref):
    """The GUI front: pcbnew-built PCBData through the REAL FanoutTab; (result, the engine kwargs the tab passed, the
    part's LAST_PARTS row, whether the worker finished)."""
    import qfn_fanout
    from qfn_fanout import lattice_method
    from kicad_parser import build_pcb_data_from_board
    from kicad_routing_plugin import swig_gui
    from wx_pump import run_until

    board = pcbnew.LoadBoard(src)
    pcbnew.GetBoard = lambda: board
    pcb_data = build_pcb_data_from_board(board)
    dialog = swig_gui.RoutingDialog(None, pcb_data, src)
    real_engine = qfn_fanout.generate_qfn_fanout
    seen, captured = {}, {}

    def _spy(footprint, pcb, **kwargs):
        seen['kwargs'] = dict(kwargs)
        return real_engine(footprint, pcb, **kwargs)

    def _capture(tracks, vias, failed_nets=None, **kw):
        captured.update(tracks=tracks, vias=vias, failed=failed_nets or [])

    import time
    shown = []                                      # (seconds, 'label'|'value', what) the tab showed while it ran

    try:
        qfn_fanout.generate_qfn_fanout = _spy
        tab = dialog.fanout_tab
        tab._apply_fanout_results = _capture          # stop at the engine boundary: no live-board mutation
        _lbl, _val = tab.status_text.SetLabel, tab.progress_bar.SetValue
        tab.status_text.SetLabel = lambda s_, _f=_lbl: (shown.append((time.monotonic(), 'label', str(s_))), _f(s_))[1]
        tab.progress_bar.SetValue = lambda v_, _f=_val: (shown.append((time.monotonic(), 'value', int(v_))), _f(v_))[1]
        fp = pcb_data.footprints[ref]
        nets = sorted({p.net_name for p in fp.pads if p.net_id and p.net_name})
        tab._run_qfn_fanout(fp, nets, tab.qfn_options.get_config())
        # (the tab runs its escape on a worker thread and collects it through wx.CallLater: a real MainLoop)
        done = run_until(lambda: not getattr(tab, '_running', False), RUN_TIMEOUT)
        row = dict(lattice_method.LAST_PARTS.get(ref) or {})
        kwargs = seen.get('kwargs')
        if kwargs is not None:
            kwargs.pop('progress_callback', None)       # live closures over the tab, not routing parameters
            kwargs.pop('cancel_check', None)
        return ({'tracks': captured.get('tracks') or [], 'vias': captured.get('vias') or [],
                 'failed': sorted(captured.get('failed') or []), 'shown': shown}, kwargs, row, done)
    finally:
        qfn_fanout.generate_qfn_fanout = real_engine
        dialog.Destroy()


def run_cli(src, ref, kwargs):
    """The CLI front: text-parsed PCBData into the shared engine with the tab's own kwargs."""
    from kicad_parser import parse_kicad_pcb
    from qfn_fanout import generate_qfn_fanout, lattice_method
    pcb = parse_kicad_pcb(src)
    tracks, vias, failed = generate_qfn_fanout(pcb.footprints[ref], pcb, **kwargs)
    return ({'tracks': tracks, 'vias': vias, 'failed': sorted(failed or [])},
            dict(lattice_method.LAST_PARTS.get(ref) or {}), len(pcb.board_info.copper_layers))


def main():
    try:
        import wx  # noqa: F401
        import pcbnew  # noqa: F401
    except ImportError:
        _reexec_into_kicad()
    import pcbnew
    import wx
    sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests', 'gui_parity')]
    import env_knobs
    from qfn_fanout import lattice_method

    keep = _arg('--keep')
    tmp = keep or tempfile.mkdtemp(prefix='krt_qfn_method_gate_')
    os.makedirs(tmp, exist_ok=True)
    try:
        # ---- the bench, saved once by pcbnew: the file the dialog opens and the CLI reads
        raw = os.path.join(tmp, 'raw.kicad_pcb')
        r = subprocess.run([sys.executable, SYNTH, raw, '--family', 'q64p5', '--order', 'shuffle', '--seed', '0',
                            '--fill', '0.5'], capture_output=True, text=True)
        if r.returncode or not os.path.isfile(raw):
            raise AssertionError(f"BROKEN TEST: synth_qfn.py failed: {r.stdout[-800:]}{r.stderr[-800:]}")
        with open(raw[:-len('.kicad_pcb')] + '.json') as fh:
            spec = json.load(fh)
        ref = spec['ref']
        src = os.path.join(tmp, 'board.kicad_pcb')
        pcbnew.SaveBoard(src, pcbnew.LoadBoard(raw))
        if not (os.path.isfile(src) and os.path.isfile(src[:-len('.kicad_pcb')] + '.kicad_pro')):
            raise AssertionError("BROKEN TEST: the bench was not saved with its project")

        print("1. the default method", flush=True)
        check("the KICAD_QFN_METHOD knob is unset (the gate grades the default)", not env_knobs.QFN_METHOD,
              repr(env_knobs.QFN_METHOD))
        check("the default is auto", lattice_method.DEFAULT_METHOD == 'auto', lattice_method.DEFAULT_METHOD)

        app = wx.App(False)  # noqa: F841 - must outlive the dialog
        wx.Log.SetActiveTarget(wx.LogStderr())
        wx.MessageBox = lambda *a, **k: wx.OK

        print(f"GUI front: real FanoutTab on the bench's {ref}", flush=True)
        gui, kwargs, gui_row, done = run_gui(pcbnew, src, ref)
        check("the tab's worker finished", done, f"not within {RUN_TIMEOUT} s")
        if not check("captured the tab's engine kwargs", bool(kwargs)):
            print(f"\nFAILED: {len(FAILS)} check(s): " + '; '.join(FAILS))
            return 1
        check("the tab passed no method (the engine's default applies)", kwargs.get('method') is None,
              repr(kwargs.get('method')))
        print(f"CLI front: text-parsed PCBData, replaying {len(kwargs)} kwargs from the tab", flush=True)
        cli, cli_row, layers = run_cli(src, ref, kwargs)
        check("the bench has a copper layer between its outer two (auto lays the lattice there)", layers > 2, layers)

        print("2. both fronts lay the part by the lattice", flush=True)
        for name, row in (('GUI', gui_row), ('CLI', cli_row)):
            check(f"{name}: path lattice, every lane out", row.get('path') == 'lattice' and row.get('lanes')
                  and row.get('out') == row.get('lanes'), {k: row.get(k) for k in ('path', 'fallback', 'lanes', 'out')})

        print("3. the same copper on both fronts", flush=True)
        check("tracks identical", _tracks_key(gui['tracks']) == _tracks_key(cli['tracks']),
              f"GUI {len(gui['tracks'])}, CLI {len(cli['tracks'])}")
        check("vias identical", _vias_key(gui['vias']) == _vias_key(cli['vias']),
              f"GUI {len(gui['vias'])}, CLI {len(cli['vias'])}")
        check("failed nets identical", gui['failed'] == cli['failed'], f"GUI {gui['failed']}, CLI {cli['failed']}")

        print("4. the copper is a lattice's", flush=True)
        check("tracks and vias laid", gui['tracks'] and gui['vias'], f"{len(gui['tracks'])} tracks, "
              f"{len(gui['vias'])} vias")

        print("6. the tab shows the lattice at work", flush=True)
        shown = gui['shown']
        run = [e for e in shown if not (e[1] == 'label' and e[2].startswith(('Applying', 'Refilling', 'Syncing',
                                                                           'Complete')))]
        t0 = shown[0][0] if shown else 0.0
        t1 = next((t for t, k, w in shown if k == 'label' and w.startswith('Applying')), shown[-1][0] if shown else 0.0)
        lattice = [w for _t, k, w in run if k == 'label' and w.startswith(f'QFN {ref}: ')]
        check("many status lines from the lattice", len(set(lattice)) >= 15, len(set(lattice)))
        for words in ('preparing the lattice', 'lattice start 1/5', 'lattice start 5/5', 'lanes'):
            check(f"a status line says '{words}'", any(words in w for w in lattice), sorted(set(lattice))[:8])
        vals = [w for t, k, w in run if k == 'value' and t <= t1 and w]
        check("the bar is set to rising values while the run lasts", len(set(vals)) >= 10
              and all(b >= a for a, b in zip(vals, vals[1:])), vals[:40])
        moves = sorted(t for t, _k, _w in run if t <= t1)
        gap = max((b - a for a, b in zip([t0] + moves, moves + [t1])), default=t1 - t0)
        check("no stretch of the run with neither moving longer than a third of it",
              t1 > t0 and gap <= (t1 - t0) / 3, f"longest {gap:.1f} s of {t1 - t0:.1f} s")

        print("5. a .kicad_dru clearance rule: both fronts hold it", flush=True)
        src_r = os.path.join(tmp, 'ruled.kicad_pcb')
        pcbnew.SaveBoard(src_r, pcbnew.LoadBoard(src))
        c_ = round(float(spec['clearance']) + float(spec['track']) / 2, 4)
        with open(src_r[:-len('.kicad_pcb')] + '.kicad_dru', 'w') as fh:
            fh.write(f'(version 1)\n(rule "R" (constraint clearance (min {c_}mm)) '
                     f'(condition "A.Type == \'Via\' && B.Type == \'Track\'"))\n')
        gui_r, kwargs_r, gui_row_r, done_r = run_gui(pcbnew, src_r, ref)
        check("the tab's worker finished (ruled board)", done_r, f"not within {RUN_TIMEOUT} s")
        cli_r, cli_row_r, _l = run_cli(src_r, ref, kwargs_r or kwargs)
        for name, row in (('GUI', gui_row_r), ('CLI', cli_row_r)):
            check(f"{name}: the lattice lays the part, the lanes the rule breaks laid again at its value",
                  row.get('path') in ('lattice', 'lattice+stubs') and row.get('clearance') == 'class'
                  and row.get('class_lanes'),
                  {k: row.get(k) for k in ('path', 'fallback', 'clearance', 'lanes', 'out')})
        check("tracks identical (ruled board)", _tracks_key(gui_r['tracks']) == _tracks_key(cli_r['tracks']),
              f"GUI {len(gui_r['tracks'])}, CLI {len(cli_r['tracks'])}")
        check("vias identical (ruled board)", _vias_key(gui_r['vias']) == _vias_key(cli_r['vias']),
              f"GUI {len(gui_r['vias'])}, CLI {len(cli_r['vias'])}")
        check("failed nets identical (ruled board)", gui_r['failed'] == cli_r['failed'],
              f"GUI {gui_r['failed']}, CLI {cli_r['failed']}")
        check("the rule moved the copper off the run without it",
              (_tracks_key(gui_r['tracks']), _vias_key(gui_r['vias']))
              != (_tracks_key(gui['tracks']), _vias_key(gui['vias'])))
    finally:
        if not keep:
            shutil.rmtree(tmp, ignore_errors=True)

    print()
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s): " + '; '.join(FAILS))
        return 1
    print("PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
