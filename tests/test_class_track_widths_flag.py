"""route.py --class-track-widths: an explicit --track-width sizes the Default
net class, and a net of another class still routes at its OWN class width --
through rip-up and reroute -- with clearance priced at that width.

Before it, an explicit --track-width turned the per-net class widths off
(they are read only when the flag is omitted), and autoroute always passes
one, so a board's wide class routed at the chain's width even under
--board-rules ("every other class at its own").

A synthetic one-layer board: a 0.5 mm `Wide` class (pattern `W*`) beside the
0.2 mm Default class. WIDE's pads sit at the left and right edges and SIG's
in the middle, one above WIDE and one below, so on one layer SIG cannot get
past a straight WIDE (the edge clearance closes the gap at either end), and
WIDE has to go round SIG's lower pad.

  1. WIDE already routed straight (input copper, at the Default width), SIG
     routed: SIG fails, the run rips WIDE (a pre-existing rip candidate),
     routes SIG straight, and routes WIDE again round SIG's lower pad -- at 0.5 mm with the flag (and SIG at 0.2), at the flag-less
     --track-width without it.
  2. A power net (--power-nets/--power-nets-widths) of the Wide class routes
     at its class width with the flag; without it at --power-nets-widths;
     and with the flag at --power-nets-widths where that is the wider.
  3. Both flagged boards pass check_drc and check_connected.
  4. A .kicad_dru track_width window on the Wide class (0.4-0.6) that
     excludes the explicit --track-width: WIDE still routes at its 0.5 mm
     class width, as with --track-width omitted.

    python3 tests/test_class_track_widths_flag.py
"""
import collections
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from kicad_parser import parse_kicad_pcb      # noqa: E402

FAILS = []
NETS = ['WIDE', 'SIG']
ID = {n: i + 1 for i, n in enumerate(NETS)}


def check(name, ok, detail=''):
    print(f"  {'PASS' if ok else 'FAIL'}  {name}"
          + (f"  ({detail})" if detail and not ok else ''))
    if not ok:
        FAILS.append(name)


def _fp(ref, x, y, net):
    return (f'  (footprint "TP:TP" (layer "F.Cu") (at {x} {y})\n'
            f'    (property "Reference" "{ref}" (at 0 0) (layer "F.SilkS") (hide yes))\n'
            f'    (pad "1" smd rect (at 0 0) (size 1 1) '
            f'(layers "F.Cu" "F.Mask") (net {ID[net]} "{net}"))\n  )\n')


def _write(tmp, name, wide_preexisting):
    pcb = os.path.join(tmp, name + '.kicad_pcb')
    body = (_fp('TP1', 1, 20, 'WIDE') + _fp('TP2', 59, 20, 'WIDE')
            + _fp('TP3', 30, 10, 'SIG') + _fp('TP4', 30, 30, 'SIG'))
    if wide_preexisting:
        body += (f'  (segment (start 1 20) (end 59 20) (width 0.2) '
                 f'(layer "F.Cu") (net {ID["WIDE"]}))\n')
    with open(pcb, 'w', encoding='utf-8') as fh:
        fh.write('(kicad_pcb (version 20241229) (generator "tctw")\n'
                 '  (general (thickness 1.6))\n'
                 '  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) '
                 '(44 "Edge.Cuts" user))\n  (net 0 "")\n'
                 + ''.join(f'  (net {ID[n]} "{n}")\n' for n in NETS)
                 + '  (gr_rect (start 0 0) (end 60 40) (stroke (width 0.1) '
                 '(type default)) (layer "Edge.Cuts"))\n' + body + ')\n')
    pro = {'board': {'design_settings': {'rules': {
               'min_clearance': 0.15, 'min_track_width': 0.15}}},
           'net_settings': {'classes': [
               {'name': 'Default', 'clearance': 0.2, 'track_width': 0.2,
                'via_diameter': 0.6, 'via_drill': 0.3},
               {'name': 'Wide', 'clearance': 0.3, 'track_width': 0.5,
                'via_diameter': 0.6, 'via_drill': 0.3}],
               'netclass_patterns': [{'netclass': 'Wide', 'pattern': 'W*'}]},
           'meta': {'filename': name + '.kicad_pro', 'version': 1}}
    with open(os.path.join(tmp, name + '.kicad_pro'), 'w', encoding='utf-8') as fh:
        json.dump(pro, fh)
    return pcb


def _route(src, out, *flags):
    r = subprocess.run([sys.executable, '-X', 'utf8',
                        os.path.join(ROOT, 'py_router', 'route.py'), src, out,
                        '--nets', '*', '--layers', 'F.Cu', '--track-width', '0.2',
                        '--grid-step', '0.1', '--escalation', 'off',
                        '--board-edge-clearance', '0.5', *flags],
                       capture_output=True, text=True, cwd=ROOT, timeout=600)
    if r.returncode != 0 or not os.path.isfile(out):
        raise AssertionError(f"route.py failed ({r.returncode}):\n"
                             f"{(r.stdout + r.stderr)[-2000:]}")
    return r.stdout + r.stderr


def _widths(path):
    p = parse_kicad_pcb(path)
    w = collections.defaultdict(collections.Counter)
    for s in p.segments:
        w[p.nets[s.net_id].name][round(s.width, 3)] += 1
    return {n: dict(c) for n, c in w.items()}


def _clean(path):
    out = []
    for tool in ('check_drc.py', 'check_connected.py'):
        r = subprocess.run([sys.executable, '-X', 'utf8',
                            os.path.join(ROOT, 'py_router', tool), path],
                           capture_output=True, text=True, cwd=ROOT, timeout=600)
        out.append((tool, r.returncode, (r.stdout + r.stderr)[-600:]))
    return out


def main():
    tmp = tempfile.mkdtemp(prefix='tctw_')
    try:
        # 1. rip-up and reroute
        src = _write(tmp, 'rip', wide_preexisting=True)
        on = os.path.join(tmp, 'rip_on.kicad_pcb')
        log = _route(src, on, '--class-track-widths')
        ripped = re.search(r"'WIDE' \(was blocking 'SIG'\): rerouted", log) is not None
        w = _widths(on)
        check('1. WIDE is ripped and routed again', ripped and 0.2 not in w.get('WIDE', {}),
              f"{w}; rip in log: {ripped}")
        check('...at its 0.5 mm class width, SIG at the 0.2 mm --track-width',
              set(w.get('WIDE', {})) == {0.5} and set(w.get('SIG', {})) == {0.2}, str(w))
        off = os.path.join(tmp, 'rip_off.kicad_pcb')
        _route(src, off)
        w0 = _widths(off)
        check('...and without the flag WIDE comes back at --track-width',
              set(w0.get('WIDE', {})) == {0.2}, str(w0))
        for tool, rc, tail in _clean(on):
            check(f'3. {tool} passes on the flagged board', rc == 0, tail)

        # 2. power nets
        src = _write(tmp, 'pwr', wide_preexisting=False)
        pw = ['--power-nets', 'WIDE', '--power-nets-widths', '0.3']
        on = os.path.join(tmp, 'pwr_on.kicad_pcb')
        log = _route(src, on, '--class-track-widths', *pw)
        w = _widths(on)
        check('2. a Wide-class power net routes at its class width with the flag',
              set(w.get('WIDE', {})) == {0.5}
              and 'route at their own net-class width' in log, str(w))
        off = os.path.join(tmp, 'pwr_off.kicad_pcb')
        _route(src, off, *pw)
        w0 = _widths(off)
        check('...and at --power-nets-widths without it',
              set(w0.get('WIDE', {})) == {0.3}, str(w0))
        for tool, rc, tail in _clean(on):
            check(f'3. {tool} passes on the flagged power board', rc == 0, tail)
        # ...and a power width wider than the class width is not narrowed
        # (autoroute asks a rail the widest width the board asks of it,
        # its class width among them)
        pw = ['--power-nets', 'WIDE', '--power-nets-widths', '0.8']
        on = os.path.join(tmp, 'pwr_wide_on.kicad_pcb')
        _route(src, on, '--class-track-widths', *pw)
        w = _widths(on)
        check('...and at --power-nets-widths where that is the wider',
              set(w.get('WIDE', {})) == {0.8}, str(w))

        # 4. a .kicad_dru track_width window on the class that excludes the
        # explicit --track-width: the class net still routes at its own
        # class width, as with --track-width omitted (not at --track-width
        # clamped into the window)
        src = _write(tmp, 'dru', wide_preexisting=False)
        with open(os.path.join(tmp, 'dru.kicad_dru'), 'w', encoding='utf-8') as fh:
            fh.write("(version 1)\n(rule \"wide_window\" "
                     "(condition \"A.NetClass == 'Wide'\")\n"
                     "  (constraint track_width (min 0.4mm) (max 0.6mm)))\n")
        on = os.path.join(tmp, 'dru_on.kicad_pcb')
        _route(src, on, '--class-track-widths')
        w = _widths(on)
        check('4. a class net under a track_width rule window: its class width',
              set(w.get('WIDE', {})) == {0.5} and set(w.get('SIG', {})) == {0.2}, str(w))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    if FAILS:
        print(f"FAILED: {len(FAILS)} check(s)")
        return 1
    print("all checks passed")
    return 0


if __name__ == '__main__':
    sys.exit(main())
