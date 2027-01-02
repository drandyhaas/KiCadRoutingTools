#!/usr/bin/env python3
"""autoroute.py: the plan it reads off a board, how it picks a board, and a run.

1. `_glob` gives every net a pattern that selects that net alone through the
   selectors the chain's tools use -- `expand_net_patterns` (route.py
   --nets), `matches_net_filter` with '!' exclusions (the fanouts) and
   `identify_power_nets` (--power-nets) -- and never starts with '!' or '-'.
   A net no pattern isolates on the board is left out of the analysis.
2. `fanout_parts` reads the pads: a grid array or a four-sided perimeter
   package is fanned out, at the pitch measured along its pad rows; a
   two-row part, a connector or magnetics by name, and a part whose pads
   form neither shape are not.
3. `analyze` on in-repo boards: planes on B.Cu for 2 layers and on the first
   two inner layers for 4+, plane layers priced up, fine-pitch parts fanned
   out on the fine grid. `kept_pours`: a pour the board already has of a
   planned plane is kept as drawn when it covers half the board or more,
   and a planned plane with only a local fill redraws them all.
   `lattice_plan`: a fine-pitch four-sided part is nudged onto the 0.1 mm
   grid (place_pose takes the move, after which none is needed) and the
   board plans 0.1; a part held (--keep-placement), with copper on its pads,
   or a fine grid array keeps the board on 0.05 and says why.
4. `route_passes` with a scripted chain: a pass is kept when it ranks above
   the best so far, fewer open nets first, then fewer DRC; --finish keeps the input
   unless a pass beats it; the iteration budget is a forecast from reported
   counts, and a pass that reports none starts no other. With route groups
   (a .kicad_dru rule keeping nets apart) a pass is one call per group, each
   from the board the one before laid, its iterations summed, and a pass not
   kept leaves the chain on the best board.
5. --effort-factor refuses a non-finite or negative value.
6. Real runs on splitflap_driver: end to end, --finish, and --finish on a
   board inside the output's own work directory with a stale sibling at the
   output -- graded by check_connected, not by autoroute's own summary.
7. The event lines (AUTOROUTE_PLAN / _STEP / _DECISION / _SUMMARY): a step
   run in process with a stand-in tool that fails, and one that succeeds,
   emits one `running` and one ending each, the failure with its exit code
   and its log's tail; on the real run every planned row ends in exactly one
   terminal state (a skipped one with its reason), the route pass carries
   its grade, and the summary names the step that shipped; a run whose
   every step fails (KRT_AUTOROUTE_FAIL_STEPS) exits 1 with a summary that
   says so.
8. A router built of another version ends the run before it plans, with the
   reason and the command; a dry run does not ask.
"""
import contextlib
import io
import json
import os
import re
import subprocess
import sys
import tempfile
from types import SimpleNamespace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import autoroute as AP                                        # noqa: E402
from fix_kicad_drc_settings import EDGE_RULE                  # noqa: E402
from net_queries import (expand_net_patterns, identify_power_nets,  # noqa: E402
                         matches_net_filter)
from run_utils import check, evidence                        # noqa: E402

BOARD = os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb')
SCRIPT = os.path.join(ROOT, 'py_router', 'autoroute.py')
FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def _stub_board(names):
    nets = {i + 1: SimpleNamespace(name=n) for i, n in enumerate(names)}
    pads = {i: [SimpleNamespace(net_name=n.name)] for i, n in nets.items()}
    return SimpleNamespace(nets=nets, pads_by_net=pads)


def test_glob():
    print("_glob through the real selectors")
    names = ['GND', '/GND', '/Analog/GND', 'GNDA', '-BATT', 'BATT', '!D[0]',
             'D[0]', 'D0', '/D[1]', 'A*B', 'AxB', 'Q?', 'QQ', '-5V', ']x', '[x',
             '+5V', '/5V', 'GN', 'x]', 'x^', '!RESET', 'RESET', '/Sheet/!RESET', 'A']
    pcb = _stub_board(names)
    ids = {n.name: i for i, n in pcb.nets.items()}
    for n in names:
        pat = AP._glob(n)
        others = sorted(set(names) - {n})
        expect(not pat.startswith(('!', '-')), f"{n!r} -> {pat!r} is not an option or an exclusion")
        expect(AP._selects_exactly(pat, n, names), f"{pat!r} isolates {n!r}")
        expect(expand_net_patterns(pcb, [pat], quiet=True) == [n],
               f"--nets {pat!r} selects only {n!r}")
        expect(sorted(expand_net_patterns(pcb, ['*', '!' + pat], quiet=True)) == others,
               f"--nets '*' '!{pat}' drops only {n!r}")
        expect([m for m in names if not matches_net_filter(m, ['*', '!' + pat])] == [n],
               f"fanout filter '!{pat}' excludes only {n!r}")
        expect(set(identify_power_nets(pcb, [pat], [0.3])) == {ids[n]},
               f"--power-nets {pat!r} widens only {n!r}")
    expect(not AP._selects_exactly(AP._glob('!D[0]'), '!D[0]', ['!D[0]', ' D[0]']),
           "'!D[0]' beside ' D[0]' cannot be isolated, and that is detected")


def _pad(x, y, w=0.25, h=0.8, drill=0.0, layers=None, num='', net_id=1):
    return SimpleNamespace(local_x=x, local_y=y, global_x=x, global_y=y, size_x=w, size_y=h, drill=drill, pad_number=num,
                           pad_type='thru_hole' if drill else 'smd', net_id=net_id,
                           layers=layers or (['*.Cu'] if drill else ['F.Cu']))


def _fp(name, pads, rotation=0.0):
    return SimpleNamespace(footprint_name=name, pads=pads, rotation=rotation)


def _qfn(n_side, pitch, ep=True):
    """A four-sided package, n_side pads a side, with an exposed pad and two
    sub-pads inside it."""
    half = (n_side - 1) * pitch / 2
    edge = half + 0.6
    pads = []
    for i in range(n_side):
        o = -half + i * pitch
        pads += [_pad(-edge, o, 0.8, 0.25), _pad(edge, o, 0.8, 0.25),
                 _pad(o, -edge), _pad(o, edge)]
    if ep:
        pads += [_pad(0, 0, 2 * half, 2 * half), _pad(-0.3, 0, 0.3, 0.3), _pad(0.3, 0, 0.3, 0.3)]
    return pads


def _grid(nx, ny, px, py, drill=0.0):
    return [_pad(i * px, j * py, 0.3, 0.3, drill) for i in range(nx) for j in range(ny)]


def _two_rows(n, pitch):
    return ([_pad(i * pitch, 0) for i in range(n)]
            + [_pad(i * pitch, 2.0) for i in range(n)])


def test_fanout_parts():
    print("fanout_parts")
    parts = {
        'U1': _fp('Package_DFN_QFN:QFN-48-1EP_7x7mm_P0.5mm', _qfn(12, 0.5)),
        'U2': _fp('Package_QFP:LQFP-64_10x10mm_P0.5mm', _qfn(16, 0.5, ep=False)),
        'U3': _fp('lib:MT53D_LPDDR4', _grid(10, 20, 0.8, 0.65)),
        'U4': _fp('Package_BGA:BGA-256_17x17mm', _grid(16, 16, 1.0, 1.0)),
        'U5': _fp('Package_DFN_QFN:DFN-8-1EP_3x2mm_P0.5mm', _two_rows(4, 0.5)),
        'U6': _fp('Package_QFP:LQFP-32_7x7mm_P0.8mm', _qfn(8, 0.8, ep=False)),
        'J1': _fp('Connector_USB:USB_C_Receptacle', _qfn(12, 0.5)),
        'J2': _fp('lib:Bus_M.2_Socket_Key_M', _two_rows(35, 0.5)),
        'J3': _fp('lib:SomeEdgeThing', _two_rows(30, 0.5)),
        'T1': _fp('lib:Trans_Eth_4.7x3.3mm', _qfn(3, 0.65)),
        'RN1': _fp('Resistor_SMD:R_Array_Convex_4x0402', _two_rows(4, 0.5)),
        'U7': _fp('Package_DIP:PLCC-44_THT-Socket', _grid(11, 11, 2.54, 2.54, drill=0.9)),
        'U8': _fp('lib:scatter', [_pad(0, 0), _pad(0.37, 1.1), _pad(1.9, 0.2), _pad(2.6, 2.2),
                                  _pad(0.9, 3.1), _pad(3.3, 0.8), _pad(1.4, 1.7)]),
        'U9': _fp('lib:DDR3_FBGA-96', [p for p in _grid(9, 16, 0.8, 0.8) if not 2.0 < p.local_x < 4.4]),
        'U14': _fp('lib:AQFN-73_7x7mm_P0.5mm',
                   [_pad(x, y, 0.25, 0.25) for i in range(12)
                    for x, y in ((-2.75 + i * 0.5, -3.25), (-2.75 + i * 0.5, 3.25),
                                 (-3.25, -2.75 + i * 0.5), (3.25, -2.75 + i * 0.5))]
                   + [_pad(x, y, 0.25, 0.25) for i in range(10)
                      for x, y in ((-2.25 + i * 0.5, -2.75), (-2.25 + i * 0.5, 2.75),
                                   (-2.75, -2.25 + i * 0.5), (2.75, -2.25 + i * 0.5))]
                   + [_pad(0, 0, 4.0, 4.0)]),
        'U15': _fp('lib:WFQFN-20', [_pad(o, e, 0.3, 0.9) for o in (-0.75, -0.25, 0.25, 0.75) for e in (-1.55, 1.55)]
                   + [_pad(e, o, 0.9, 0.3) for o in (-0.75, -0.25, 0.25, 0.75) for e in (-1.55, 1.55)]
                   + [_pad(x, y, 0.35, 0.35) for x in (-1.25, 1.25) for y in (-1.25, 1.25)]
                   + [_pad(0, 0, 1.8, 1.8)]),
        'U16': _fp('lib:QFN-20-1EP_3x3mm_P0.4mm_ThermalVias',
                   [_pad(o, e, 0.2, 0.7) for o in (-0.8, -0.4, 0, 0.4, 0.8) for e in (-1.45, 1.45)]
                   + [_pad(e, o, 0.7, 0.2) for o in (-0.8, -0.4, 0, 0.4, 0.8) for e in (-1.45, 1.45)]
                   + [_pad(0, 0, 1.5, 1.5)]
                   + [_pad(x, y, 0.6, 0.6, layers=['F.Paste']) for x in (-0.41, 0.41) for y in (-0.41, 0.41)]),
        'U13': _fp('lib:IMX283', [_pad(x + (0.001 if y > 3 else 0), y, 0.9, 0.9)
                                  for x in (0, 1.5, 3.0, 4.5, 6.0, 7.5) for y in (0, 1.5, 3.0, 4.5, 6.0, 7.5)]
                   + [_pad(x, y, 2.4, 2.4) for x in (-1.5, 9.0) for y in (-1.5, 9.0)]),
        # 5 x 7 mm VQFN turned 90 degrees: its 5.7 x 3.7 exposed pad is 3.7
        # wide in the footprint's own frame, clear of the side pads at 2.4.
        'U17': _fp('lib:VQFN-40_5x7mm', [_pad(e, -2.75 + i * 0.5, 0.6, 0.25) for i in range(12) for e in (-2.4, 2.4)]
                   + [_pad(-1.75 + i * 0.5, e, 0.25, 0.6) for i in range(8) for e in (-3.4, 3.4)]
                   + [_pad(0, 0, 5.7, 3.7, num='41')], rotation=90.0),
        'U18': _fp('lib:QFN-20_BottomPad', [_pad(o, e, 0.2, 0.7) for o in (-0.8, -0.4, 0, 0.4, 0.8) for e in (-1.45, 1.45)]
                   + [_pad(e, o, 0.7, 0.2) for o in (-0.8, -0.4, 0, 0.4, 0.8) for e in (-1.45, 1.45)]
                   + [_pad(0, 0, 1.5, 1.5), _pad(0, 0, 4.0, 4.0, layers=['B.Cu'])]),
        'U19': _fp('lib:S-PWSON-N10', [_pad(e, -1.0 + i * 0.5, 0.85, 0.28, num=str(i + 1))
                                       for i in range(5) for e in (-1.475, 1.475)]
                   + [_pad(0, 0, 1.7, 2.15, num='11')]
                   + [_pad(-0.6 + i * 0.4, e, 0.23, 0.6, num='11') for i in range(4) for e in (-1.425, 1.425)]),
        # Texas RGY-24 as orangecrab's library draws it: the exposed pad is
        # numbered 12, like a real pin.
        'U21': _fp('lib:Texas_RGY_R-PVQFN-N24', [_pad(e, -2.25 + i * 0.5, 0.96, 0.28, num=str(i + (2 if e < 0 else 13)))
                                                for i in range(10) for e in (-1.795, 1.795)]
                   + [_pad(x, e, 0.28, 0.97, num=n) for x, e, n in ((-0.75, 2.795, '1'), (0.75, 2.795, '24'),
                                                                      (-0.75, -2.795, '12'), (0.75, -2.795, '13'))]
                   + [_pad(0, 0, 2.05, 3.1, num='12')]),
        'U20': _fp('lib:SON-10_doubled_lands',
                   [_pad(e * k, -1.0 + i * 0.5, w, 0.28, num=f"{i}{'LR'[e > 0]}")
                    for i in range(5) for e in (-1, 1) for k, w in ((1.76, 0.28), (1.475, 0.85))]),
        'U10': _fp('lib:Raspberry-Pi-4-Compute-Module',
                   [_pad(x, i * 0.4, 0.7, 0.2) for x in (-2.0, 1.08, 31.92, 35.0) for i in range(50)]),
        'U11': _fp('lib:UDFN-10_1.0x2.5mm_P0.5mm',
                   [_pad(x, i * 0.5, 0.25, 0.62) for x in (-0.388, 0.388) for i in (0, 1, 3, 4)]
                   + [_pad(-0.35, 1.0, 0.45, 0.7), _pad(0.412, 1.0, 0.45, 0.57)]),
        'U12': _fp('lib:GSG-LXES1TBCC2', [_pad(0, 0, 0.5, 1.1)]
                   + [_pad(x, y, 0.9, 0.3) for x in (-0.5, 0, 0.5) for y in (-0.95, 0.95)]),
        'U22': _fp('lib:BGA-381_pitch0.8mm',
                   [_pad(x * 0.8, y * 0.8, 0.4, 0.4, net_id=(x + y) % 3)
                    for x in range(-9, 10) for y in range(-9, 10)]
                   + [_pad(sx * 8.5, sy * 8.0, 0.127, 0.508, net_id=0)
                      for sx in (-1, 1) for sy in (-1, 1)]
                   + [_pad(sx * 8.0, sy * 8.5, 0.508, 0.127, net_id=0)
                      for sx in (-1, 1) for sy in (-1, 1)]),
        # (a shape the fan-out tool itself refuses: a card edge, whose fingers on the two sides of the board lie on one another)
        'J4': _fp('lib:PCB-Edge_2x130', [_pad(i * 0.25, 0, 0.15, 2.0, layers=[side]) for i in range(130) for side in ('F.Cu', 'B.Cu')]),
    }
    got = {r: (t, p) for r, t, p in AP.fanout_parts(SimpleNamespace(footprints=parts))}
    expect(got.get('U1') == ('qfn', 0.5), f"QFN with an exposed pad: perimeter at 0.5 ({got.get('U1')})")
    expect(got.get('U2') == ('qfn', 0.5), f"LQFP-64: perimeter at 0.5 ({got.get('U2')})")
    expect(got.get('U3') == ('bga', 0.65), f"0.8 x 0.65 grid: each axis on its own lattice, pitch 0.65 ({got.get('U3')})")
    expect(got.get('U4') == ('bga', 1.0), f"16 x 16 grid at 1.0, depth 8 ({got.get('U4')})")
    expect('U6' not in got, "LQFP-32 at 0.8 with 32 pads: a perimeter, under the >40-pad bar")
    expect(got.get('U9') == ('bga', 0.8), f"DDR3 ball map with its empty middle columns ({got.get('U9')})")
    expect(got.get('U13') == ('bga', 1.5), f"a column jittered by 1 um is one column ({got.get('U13')})")
    expect(got.get('U22') == ('bga', 0.8), f"net-less corner markers off the ball lattice are set aside, "
                                           f"net-less balls kept ({got.get('U22')})")
    expect(got.get('U14') == ('qfn', 0.5), f"aQFN: a second staggered ring is a perimeter ({got.get('U14')})")
    expect(got.get('U15') == ('qfn', 0.5), f"corner pads set in from the sides ({got.get('U15')})")
    expect(got.get('U16') == ('qfn', 0.4), f"paste-only apertures are not pads ({got.get('U16')})")
    expect(got.get('U17') == ('qfn', 0.5), f"an exposed pad measured in the footprint's frame ({got.get('U17')})")
    expect(got.get('U18') == ('qfn', 0.4), f"a B.Cu pad does not swallow F.Cu pads ({got.get('U18')})")
    expect(got.get('U21') == ('qfn', 0.5), f"an exposed pad numbered like a pin leaves that pin a pin ({got.get('U21')})")
    expect(got.get('U10') == ('mezz', 0.4), f"a compute module's two connectors: a mezzanine at 0.4 ({got.get('U10')})")
    for r, why in (('U5', 'a two-row DFN'), ('J1', 'a connector by name, whatever its pads'),
                   ('J2', 'an M.2 socket'), ('J3', 'two rows, whatever its name'),
                   ('T1', 'magnetics by name'), ('RN1', "a resistor array's corner pads are not sides"),
                   ('U7', 'a through-hole socket'), ('U8', 'pads that form no shape'),
                   ('U11', 'two rows with an offset centre pad are not four columns'),
                   ('U12', 'two rows and a centre pad are not a 3 x 3 grid'),
                   ('U19', "an exposed pad's fingers at the package edge are not sides"),
                   ('U20', 'a two-row part whose pins are each drawn as two lands'),
                   ('J4', 'one line of pads, which qfn_fanout refuses')):
        expect(r not in got, f"{r} not fanned out: {why}")
    # An array that fills its board, 1.25 mm from the edge all round, is the board's own contacts; with room on one side it is a part like any other.
    field = [_pad(p.local_x + 1.25, p.local_y + 1.25, 0.7, 0.7) for p in _grid(12, 12, 1.25, 1.25)]
    for x1, tool in ((16.25, None), (24.0, 'bga')):
        board = SimpleNamespace(footprints={'U1': _fp('lib:Module-side', field)}, board_info=SimpleNamespace(board_bounds=(0.0, 0.0, x1, 16.25)))
        ref = AP.fanout_census(board)['U1']
        expect(ref[0] == tool and ('fills the board to its edge' in ref[2]) == (not tool), f"a field of 13.75 mm on a board of {x1:g} x 16.25 mm: {ref}")


def test_analyze():
    print("analyze")
    a = AP.analyze(BOARD)
    expect(a['layers'] == ['F.Cu', 'B.Cu'], "splitflap: 2 layers")
    expect(a['planes'] == [('GND', 'B.Cu')], f"splitflap: GND on B.Cu ({a['planes']})")
    expect(a['parts'] == [] and a['grid'] == 0.1, "splitflap: no fanout, 0.1 grid")
    expect(a['plane_nets'][0] in a['power_nets'], "plane net is a power net")
    expect(all(n in a['globs'] for n in a['power_nets'] + a['pair_nets']),
           "every net the chain names has a verified pattern")
    expect(a['clearance'] > 0, "a clearance floor")

    b = AP.analyze(os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb'))
    L = b['layers']
    expect(len(L) == 6 and [l for _, l in b['planes']] == [L[1], L[4]],
           f"orangecrab: 6 layers, planes on In1 and In4, next to every signal layer ({b['planes']})")
    expect(b['planes'][0][0] == 'GND' and b['planes'][1][0] != 'GND',
           f"orangecrab: GND, then the dominant rail ({b['planes']})")
    expect(b['layer_costs'] == [1.0, -1.0, 1.0, 1.0, -1.0, 1.0],
           f"orangecrab: signals kept off the planes ({b['layer_costs']})")
    b3 = AP.analyze(os.path.join(ROOT, 'kicad_files', 'orangecrab_ext_pll.kicad_pcb'), plane_cost=3.0)
    expect(b3['layer_costs'] == [1.0, 3.0, 1.0, 1.0, 3.0, 1.0],
           f"orangecrab: a positive plane cost prices the planes instead ({b3['layer_costs']})")
    tools = {r: t for r, t, _ in b['parts']}
    expect(tools.get('U1') == 'bga' and 'qfn' in tools.values(),
           f"orangecrab: BGAs and fine-pitch QFNs fanned out ({tools})")
    expect(b['grid'] == 0.05 and b['congested'], "orangecrab: fine grid, congested")

    c = AP.analyze(os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb'))
    expect({'/IO_Banks/VIOA', '/IO_Banks/VIOB'} <= set(c['power_nets']),
           f"glasgow: IO bank supplies no pattern names are rails by their power pins ({c['power_nets']})")


def test_kept_pours():
    """A board's own pour of a planned plane is kept as drawn when it covers
    half the board or more; a local fill of a planned plane redraws them all."""
    print("kept pours")

    def Z(net, layer, w, h):
        return SimpleNamespace(net_name=net, layer=layer,
                               polygon=[(0, 0), (w, 0), (w, h), (0, h)])
    planes = [('GND', 'B.Cu')]
    expect(AP.kept_pours(planes, [Z('GND', 'B.Cu', 90, 90)], 100 * 100) == planes,
           "a pour over 81% of the board is the plane: kept")
    expect(AP.kept_pours(planes, [Z('GND', 'B.Cu', 10, 10)], 100 * 100) == [],
           "a 1% local fill: redrawn")
    expect(AP.kept_pours(planes, [Z('GND', 'B.Cu', 10, 10), Z('GND', 'B.Cu', 90, 90)],
                         100 * 100) == planes,
           "a local fill beside the plane-sized pour: the plane is there, kept")
    expect(AP.kept_pours(planes, [Z('GND', 'F.Cu', 90, 90), Z('VCC', 'B.Cu', 90, 90)],
                         100 * 100) == [],
           "another layer's pour or another net's: nothing to keep")
    p4 = [('GND', 'In1.Cu'), ('VCC', 'In2.Cu')]
    expect(AP.kept_pours(p4, [Z('GND', 'In1.Cu', 90, 90), Z('VCC', 'In2.Cu', 20, 20)],
                         100 * 100) == [],
           "one planned plane only a local fill: none kept, the step keeps all or none")
    a = AP.analyze(BOARD)
    expect(a['kept_pours'] == [], f"splitflap: no pour of its own to keep ({a['kept_pours']})")


def test_lattice_plan():
    """A fine-pitch four-sided part is put on the 0.1 mm grid rather than the
    board on 0.05: the move that puts its pin rows on the grid, or why not."""
    print("lattice plan")
    row = lambda *at: AP._onto_lines([(v, 0.0) for v in at], 0.1)                     # noqa: E731
    expect(row(179.65, 179.25, 180.05) == (-0.05, 3), "a row 0.05 off the grid moves 0.05 back")
    expect(row(0.0, 0.5, 1.0) == (0.0, 3), "a row on the grid stays")
    expect(row(0.0, 0.35)[1] == 1, "rows at two offsets: no one move")
    expect(row() == (0.0, 0), "no row along this axis: no move")

    def plan(name, **kw):
        with contextlib.redirect_stdout(io.StringIO()):
            return AP.analyze(os.path.join(ROOT, 'kicad_files', name), **kw)
    g = plan('glasgow_revC.kicad_pcb')
    mv = g['moves'].get('U1')
    expect(g['grid'] == 0.1 and g['lattice_parts'] == ['U1'] and mv
           and abs(mv[0]) < 1e-9 and abs(mv[1] + 0.05) < 1e-9,
           f"glasgow: U1 (0.5 mm QFN) nudged (0, -0.05) and the board on 0.1 ({g['grid']}, {g['moves']})")
    rows = {r['tag']: r for r in AP.plan_steps(g)['steps']}
    expect('align' in rows and 'U1' in rows['align']['what'],
           f"glasgow: the plan carries the align step ({list(rows)})")
    k = plan('glasgow_revC.kicad_pcb', keep_placement=True)
    expect(k['grid'] == 0.05 and not k['moves'] and '--keep-placement' in k['fine_why'],
           f"glasgow --keep-placement: no move, on 0.05, and why ({k['grid']}, {k['fine_why']})")
    h = plan('haasoscope_pro_max_test.kicad_pcb')
    expect(h['grid'] == 0.1 and h['moves'] == {} and h['lattice_parts'] == ['U2'],
           f"haasoscope: U2 already on the grid, nothing moves ({h['moves']})")
    q = plan('qfn_diffpair_escape.kicad_pcb')
    expect(q['grid'] == 0.05 and not q['moves'] and 'copper' in q['fine_why'],
           f"copper on the part's pads: it stays, on 0.05 ({q['grid']}, {q['fine_why']})")
    o = plan('orangecrab_ext_pll.kicad_pcb')
    expect(o['grid'] == 0.05 and 'bga_fanout' in o['fine_why'],
           f"a fine grid array keeps the board on 0.05 ({o['fine_why']})")

    # the move itself: place_pose takes it, and the moved part needs none
    with tempfile.TemporaryDirectory() as td:
        out = os.path.join(td, 'moved.kicad_pcb')
        dx, dy, x, y, _rot = mv
        r = subprocess.run([sys.executable, '-X', 'utf8',
                            os.path.join(ROOT, 'py_placer', 'place_pose.py'),
                            os.path.join(ROOT, 'kicad_files', 'glasgow_revC.kicad_pcb'), out,
                            'set', 'U1', f'{x + dx:.6f}', f'{y + dy:.6f}', '--allow-routed'],
                           capture_output=True, text=True)
        expect(r.returncode == 0 and os.path.isfile(out),
               f"place_pose takes the nudge (exit {r.returncode}: {r.stdout[-200:]})")
        if os.path.isfile(out):
            with contextlib.redirect_stdout(io.StringIO()):
                m = AP.analyze(out)
            expect(m['moves'] == {} and m['grid'] == 0.1,
                   f"the nudged part is on the grid: nothing more to move ({m['moves']})")


class ScriptedChain(AP.ChainEvents):
    """Chain.run and Chain.grade replaced by a script: per pass
    (grade or None, iterations or None); `input` grades the starting board."""

    def __init__(self, passes, input_grade=None):
        self.passes = list(passes)
        self.input_grade = input_grade
        self.last_iterations = None
        self.runs = 0
        self.cur = 'in'
        self.steps = []

    def grade(self, board):
        if board == 'in':
            return self.input_grade
        return self.passes[int(board[3:]) - 1][0]

    def run(self, kind, args, tag, **kw):
        self.runs += 1
        self.last_iterations = self.passes[self.runs - 1][1]
        self.steps.append({'tag': tag, 'ok': True})
        return f'out{self.runs}', {}, {}

    def accept(self, out):
        self.cur = out


def G(n_open, drc=0):
    return {'open': n_open, 'drc': drc, 'open_nets': []}


def _passes(script, effort_factor=2.0, finish=False, input_grade=None):
    a = dict(clearance=0.1, track=0.1, via=0.45, drill=0.2, grid=0.1,
             power_nets=[], congested=False, globs={})
    ch = ScriptedChain(script, input_grade)
    _, best, g = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '1.5'],
                                 effort_factor, finish=finish)
    return ch.runs, best, g and (g['open'], g['drc'])


def test_passes():
    print("route_passes")
    expect(_passes([(G(0), 100)] * 3) == (1, 'out1', (0, 0)), "zero open: one pass")
    expect(_passes([(G(5), 100), (G(3), 50), (G(2), 40)]) == (3, 'out3', (2, 0)),
           "improving within budget: three passes")
    expect(_passes([(G(5), 100), (G(5), 50), (G(1), 10)]) == (2, 'out1', (5, 0)),
           "a pass no better than the best is not kept and ends the passes")
    expect(_passes([(G(5, 2), 100), (G(0, 3), 50), (G(0), 10)]) == (2, 'out2', (0, 3)),
           "fewer open nets bought with more DRC is kept: completion first")
    expect(_passes([(G(5, 2), 100), (G(4, 3), 50), (G(1), 10)]) == (3, 'out3', (1, 0)),
           "a pass closing nets with more DRC is kept and the passes go on")
    expect(_passes([(G(4, 3), 100), (G(5, 0), 50), (G(1), 10)]) == (2, 'out1', (4, 3)),
           "fewer DRC bought with more open nets is not kept")
    expect(_passes([(G(5, 3), 100), (G(5, 1), 50), (G(5, 1), 10)]) == (3, 'out2', (5, 1)),
           "fewer DRC at the same open count is kept")
    expect(_passes([(G(5), 100), (G(3), 120), (G(1), 10)]) == (2, 'out2', (3, 0)),
           "100 + 120 + 120 > 2 x 100: pass 3 not started")
    expect(_passes([(G(5), 100), (G(3), 120), (G(1), 10)], effort_factor=3.4) == (3, 'out3', (1, 0)),
           "100 + 120 + 120 = 340 <= 3.4 x 100: the forecast admits equality")
    expect(_passes([(G(5), 100), (G(3), None), (G(1), 10)]) == (2, 'out2', (3, 0)),
           "a pass that reports no iterations starts no further pass")
    expect(_passes([(G(5), None), (G(3), 10)]) == (1, 'out1', (5, 0)),
           "a first pass with no iterations gives no budget")
    expect(_passes([(G(5), 0), (G(3), 0), (G(1), 0)]) == (3, 'out3', (1, 0)),
           "zero reported iterations: 0 + 0 <= 2 x 0, the passes run")
    expect(_passes([(None, 100)]) == (1, 'out1', None),
           "an ungraded first pass still ships (full chain)")

    print("route_passes --finish")
    expect(_passes([(G(30, 71), 100)], finish=True, input_grade=G(30, 53)) == (1, 'in', (30, 53)),
           "a pass adding DRC without closing a net loses to the input")
    expect(_passes([(G(31, 0), 100)], finish=True, input_grade=G(30, 5)) == (1, 'in', (30, 5)),
           "a pass opening a net loses to the input")
    expect(_passes([(G(2, 1), 100), (G(1, 1), 50), (G(1, 1), 50)], finish=True,
                   input_grade=G(4, 1)) == (3, 'out2', (1, 1)),
           "passes that beat the input are kept, a tie is not")
    expect(_passes([(G(2), 100)], finish=True, input_grade=G(0, 3)) == (0, 'in', (0, 3)),
           "a fully connected input runs no pass")
    expect(_passes([(G(2), 100)], finish=True, input_grade=None) == (0, None, None),
           "an input that cannot be graded runs no pass")


class GroupChain(AP.ChainEvents):
    """A scripted chain that records each call: (tag, parent, the board it
    read, its --nets) and returns out<n>; ITERS per call, GRADES per board."""

    def __init__(self, iters, grades):
        self.iters, self.grades = list(iters), grades
        self.calls, self.cur, self.steps = [], 'in', []
        self.last_iterations = None

    def grade(self, board):
        return self.grades[board]

    def run(self, kind, args, tag, parent=None, hold=False, fewer=None, anew=False):
        self.calls.append((tag, parent, self.cur, args[args.index('--nets') + 1:args.index('--no-bga-zones')]))
        self.deferred = getattr(self, 'deferred', []) + ['--defer-audits' in args]
        self.last_iterations = self.iters[len(self.calls) - 1]
        self.steps.append({'tag': tag, 'ok': True})
        return f'out{len(self.calls)}', {}, {}

    def accept(self, out):
        self.cur = out


def test_route_groups():
    print("route_passes with route groups (a .kicad_dru rule keeping nets apart)")
    groups = [['*', '!A', '!B'], ['A'], ['B']]
    a = dict(clearance=0.1, track=0.1, via=0.45, drill=0.2, grid=0.1,
             power_nets=[], congested=False, globs={}, route_groups=groups)
    # pass 1: 40+30+30 = 100 iterations, 5 open; pass 2: 3 x 40, 3 open;
    # pass 3 would make 100 + 120 + 120 > 2 x 100 and is not started
    ch = GroupChain([40, 30, 30, 40, 40, 40], {'out3': G(5), 'out6': G(3)})
    _, best, g = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '1.5'])
    expect([c[0] for c in ch.calls] == ['route', 'route_g2', 'route_g3',
                                        'route_p2', 'route_p2_g2', 'route_p2_g3'],
           f"each pass is one call per group, the first under the pass's own tag ({[c[0] for c in ch.calls]})")
    expect([c[1] for c in ch.calls] == [None, 'route', 'route', None, 'route_p2', 'route_p2'],
           "the added calls sit under the pass's row")
    expect([c[3] for c in ch.calls[:3]] == groups, "each call routes its group's --nets")
    expect(ch.deferred == [True, True, False, True, True, False],
           f"every call of a pass but its last defers the end-of-run audits ({ch.deferred})")
    expect([c[2] for c in ch.calls] == ['in', 'out1', 'out2', 'out3', 'out4', 'out5'],
           "each call reads the board the one before it laid; a kept pass's board starts the next")
    expect(best == 'out6' and g['open'] == 3 and len(ch.calls) == 6,
           "the iteration budget sums a pass's calls: pass 3 not started (100 + 120 + 120 > 200)")
    ch = GroupChain([40, 30, 30, 40, 40, 40], {'out3': G(5), 'out6': G(5)})
    _, best, g = AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '1.5'])
    expect(best == 'out3' and ch.cur == 'out3',
           f"a pass not kept leaves the chain on the best board, not on its own last call's ({best}, {ch.cur})")
    ch = GroupChain([100, 50, 10], {'out1': G(5), 'out2': G(3), 'out3': G(1)})
    _, best, _ = AP.route_passes(ch, dict(a, route_groups=[]), ['F.Cu', 'B.Cu'], ['1', '1.5'])
    expect([c[3] for c in ch.calls] == [['*']] * 3 and best == 'out3',
           "no route groups: one '*' call per pass, as before")
    expect(ch.deferred == [False] * 3, "...and none of them defers its audits")


def _events(text):
    """[(token, payload)] for the AUTOROUTE_* JSON lines of TEXT, in order."""
    out = []
    for line in text.splitlines():
        for tok in ('AUTOROUTE_PLAN', 'AUTOROUTE_STEP', 'AUTOROUTE_DECISION',
                    'AUTOROUTE_SUMMARY'):
            if line.startswith(tok + ': '):
                out.append((tok, json.loads(line[len(tok) + 2:])))
    return out


def test_skip_reasons():
    print("route_passes: why a pass did not run")
    a = dict(clearance=0.1, track=0.1, via=0.45, drill=0.2, grid=0.1,
             power_nets=[], congested=False, globs={})
    for script, want in (([(G(0), 100)] * 3, {'route_p2': 'no open net left'}),
                         ([(G(5), 100), (G(5), 50)], {'route_p3': 'was not kept'}),
                         ([(G(5), 100), (G(3), 120)], {'route_p3': 'effort budget'})):
        ch = ScriptedChain(script)
        with contextlib.redirect_stdout(io.StringIO()):
            AP.route_passes(ch, a, ['F.Cu', 'B.Cu'], ['1', '1.5'], 2.0)
        for tag, why in want.items():
            expect(why in ch.skipped.get(tag, ''),
                   f"{tag} skipped because {why!r} ({ch.skipped})")


def test_step_events():
    print("Chain.run events, with stand-in tools")
    with tempfile.TemporaryDirectory() as tmp:
        bad = os.path.join(tmp, 'bad_tool.py')
        with open(bad, 'w') as fh:
            fh.write("import sys\nprint('reading the board')\n"
                     "print('ERROR: the stand-in tool gave up', file=sys.stderr)\n"
                     "sys.exit(4)\n")
        good = os.path.join(tmp, 'good_tool.py')
        with open(good, 'w') as fh:
            fh.write("import sys\nopen(sys.argv[2], 'w').write('x')\n"
                     "print('JSON_SUMMARY: {\"plane_zones\": [{\"net\": \"GND\", "
                     "\"layer\": \"B.Cu\"}], \"status\": \"ok\"}')\n")
        src = os.path.join(tmp, 'in.kicad_pcb')
        open(src, 'w').write('x')
        saved = dict(AP.TOOLS)
        AP.TOOLS['planes'], AP.TOOLS['decap'] = good, bad
        buf = io.StringIO()
        try:
            ch = AP.Chain(src, tmp)
            with contextlib.redirect_stdout(buf):
                ok_out, _, _ = ch.run('planes', ['{IN}', '{OUT}'], 'planes')
                bad_out, _, _ = ch.run('decap', ['{IN}', '{OUT}'], 'decap')
        finally:
            AP.TOOLS.clear()
            AP.TOOLS.update(saved)
        ev = [p for tok, p in _events(buf.getvalue()) if tok == 'AUTOROUTE_STEP']
        expect([(e['tag'], e['state']) for e in ev] == [
            ('planes', 'running'), ('planes', 'done'), ('decap', 'running'),
            ('decap', 'failed')], f"one running and one ending per step ({[(e['tag'], e['state']) for e in ev]})")
        done, failed = ev[1], ev[3]
        expect(ok_out and done['board'] == ok_out and done['result'] == 'poured GND on B.Cu'
               and done['rc'] == 0 and isinstance(done['seconds'], float),
               f"a done step carries its board, result, rc and seconds ({done})")
        expect(bad_out is None and failed['rc'] == 4 and failed['board'] is None,
               f"a failed step carries its exit code and no board ({failed})")
        expect(any('the stand-in tool gave up' in ln for ln in failed.get('error_tail') or ()),
               f"a failed step carries its log's tail ({failed.get('error_tail')})")
        expect('exit code 4' in failed['result'], f"its result says why ({failed['result']})")
        expect(failed['cmd'][0] == 'bad_tool.py' and failed['cmd'][1:] == [src, os.path.join(
            tmp, 'step02_decap.kicad_pcb')], f"its command line is the tool's ({failed['cmd']})")
        expect(os.path.isfile(failed['log']), "its log path is a file")


def test_failed_run():
    print("a run whose every step fails")
    env = dict(os.environ, KRT_AUTOROUTE_FAIL_STEPS='planes,route')
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'routed.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', SCRIPT, BOARD, out],
                           capture_output=True, text=True, timeout=600, env=env)
        expect('Traceback' not in r.stdout + r.stderr, "no traceback")
        expect(r.returncode == 1, f"exit 1 (rc={r.returncode})")
        ev = _events(r.stdout)
        steps = [p for tok, p in ev if tok == 'AUTOROUTE_STEP']
        ends = {p['tag']: p for p in steps if p['state'] != 'running'}
        expect(ends.get('planes', {}).get('state') == 'failed'
               and ends.get('route', {}).get('state') == 'failed',
               f"planes and route fail ({[(p['tag'], p['state']) for p in steps]})")
        expect(any(AP.FAIL_STEP_MESSAGE in ln
                   for ln in ends.get('route', {}).get('error_tail') or ()),
               "the failed step's tail carries its error")
        expect('failed' in ends.get('route_p2', {}).get('reason', ''),
               f"the later passes are skipped because the route failed ({ends.get('route_p2')})")
        summ = [p for tok, p in ev if tok == 'AUTOROUTE_SUMMARY']
        expect(len(summ) == 1 and summ[0].get('error') and summ[0]['final_step'] is None,
               f"the summary says no board shipped ({summ})")
        expect(not os.path.exists(out), "no output board")


def test_no_route_pass_finished():
    """every route pass dies and the steps before them do not: the board with those is written, and the run says last of all what the passes
    died of, and ends as a failure (it had ended as any other run, a hundred and more nets open)"""
    print("a run whose route passes all fail")
    env = dict(os.environ, KRT_AUTOROUTE_FAIL_STEPS='route')
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'routed.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', SCRIPT, BOARD, out], capture_output=True, text=True, timeout=600, env=env)
        expect('Traceback' not in r.stdout + r.stderr, "no traceback")
        expect(r.returncode == 1 and os.path.isfile(out), f"exit 1, and the board of the steps before is written (rc={r.returncode})")
        summ = [p for tok, p in _events(r.stdout) if tok == 'AUTOROUTE_SUMMARY']
        why = f'no route pass finished (route: {AP.FAIL_STEP_MESSAGE})'
        expect(len(summ) == 1 and summ[0].get('error') == why and summ[0]['final_tag'] and summ[0]['open'],
               f"the summary says what the pass died of ({[(s.get('error'), s['final_tag'], s['open']) for s in summ]})")
        said = [ln for ln in r.stdout.splitlines() if ln.startswith('AUTOROUTE: ')]
        expect(said and said[-1].startswith(f'AUTOROUTE: {why}'), f"and so does the last line ({said[-1:]})")
    steps = lambda *ok: SimpleNamespace(work=os.curdir, steps=[{'tool': 'route', 'tag': f'p{k}', 'ok': o, 'log': os.devnull} for k, o in enumerate(ok)])  # noqa: E731
    expect(AP.route_deaths(steps(False, True)) == {} == AP.route_deaths(steps()), "one pass that finished, or none asked for: nothing died")
    expect(AP.route_deaths(steps(False, False)) == dict.fromkeys(('p0', 'p1'), 'nothing in its log'), "a pass that said nothing is named all the same")


def test_a_failed_step_is_named():
    """a step that ends with an error and a board that ships whole without it: the run says so by its name and its last word, and the summary
    carries it (a pair step died of a missing name, the pairs were routed as single tracks, and nothing but a word in the middle said so)"""
    print("a step that failed on a board that ships")
    said = 'Traceback (most recent call last):\n  File "x.py", line 3\nAttributeError: no such thing\n'
    for text, want in ((f'CMD: x\n{said}\nWall time: 1.0s (whole run)\nEXIT=1\n', 'AttributeError: no such thing'),
                       ('ERROR: U2 is not a grid array\n  Use the other tool\nEXIT=1\n', 'ERROR: U2 is not a grid array'),
                       ('nothing matched, so nothing was routed.\nJSON_SUMMARY: {}\nEXIT=2\n', 'nothing matched, so nothing was routed.'),
                       ('CMD: x\nEXIT=3\n', 'nothing in its log')):
        expect(AP.last_word(text) == want, f"the last word of a log: {want!r} ({AP.last_word(text)!r})")

    def row(tag, rc, tool='route', parent=None):
        return dict(tag=tag, rc=rc, ok=rc == 0, tool=tool, parent=parent, why='why ' + tag)
    steps = [row('align', 4, 'pose'), row('fanout_U1', 1, 'bga'), row('fanout_U1_r1', 0, 'bga', 'fanout_U1'), row('fanout_U2', 0, 'bga'),
             row('fanout_U2_refan', 1, 'bga', 'fanout_U2'), row('fanout_U3', 1, 'qfn'), row('fanout_U3_r1', 1, 'qfn', 'fanout_U3'),
             row('diffpairs', 1, 'diff'), row('route', 0)]
    want = {'fanout_U2': 'why fanout_U2_refan', 'fanout_U3': 'why fanout_U3', 'diffpairs': 'why diffpairs'}
    expect(AP.failed_steps(steps) == want, f"named: what nothing after it made good, once a part; not a move that was refused ({AP.failed_steps(steps)})")
    expect(AP.failed_steps([row('route', 0)]) == {} and AP.said_of_failed({}) == '', "none failed: nothing is said")
    ended = dict(row('route_p2', 4, parent='route'), ok=True)
    expect(AP.failed_steps([row('route', 1), ended]) == {'route': 'why route'}, "a pass that ended by its own plan is no failed step, and makes none good")
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'routed.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', SCRIPT, BOARD, out], capture_output=True, text=True, timeout=600,
                           env=dict(os.environ, KRT_AUTOROUTE_FAIL_STEPS='planes'))
        expect(r.returncode == 0 and os.path.isfile(evidence(out, 'the routed board')), f"the board ships (rc={r.returncode})")
        summ = [p for tok, p in _events(r.stdout) if tok == 'AUTOROUTE_SUMMARY'][-1]
        expect(summ.get('failed') == {'planes': AP.FAIL_STEP_MESSAGE}, f"the summary names the step ({summ.get('failed')})")
        last = [ln for ln in r.stdout.splitlines() if ln.startswith('AUTOROUTE: ')][-1:]
        expect(last == ['AUTOROUTE: ' + AP.said_of_failed(summ['failed'])] and 'planes' in last[0], f"and so does the last line ({last})")


def test_plane_layers():
    print("plane_layers")
    for n, want in ((2, []), (4, [1, 2]), (6, [1, 4]), (8, [1, 3, 6]), (10, [1, 2, 5, 8])):
        got = AP.plane_layers(n)
        expect(got == want, f"{n} layers: planes at {want} ({got})")
        expect(n < 4 or all(i in got or i - 1 in got or i + 1 in got for i in range(n)),
               f"{n} layers: every layer is a plane or next to one")
    for bad in ('nan', '0'):
        check([sys.executable, '-X', 'utf8', SCRIPT, BOARD, os.devnull + '.kicad_pcb',
               '--plane-layer-cost', bad], refuse='must be a finite nonzero number', code=2,
              allow=('error: argument',))
        expect(True, f"--plane-layer-cost {bad} refused for its reason")


def test_effort_factor():
    print("--effort-factor")
    for bad in ('nan', 'inf', '-1'):
        check([sys.executable, '-X', 'utf8', SCRIPT, BOARD, os.devnull + '.kicad_pcb',
               '--effort-factor', bad], refuse='must be a finite number >= 0', code=2,
              allow=('error: argument',))
        expect(True, f"--effort-factor {bad} refused for its reason")


def test_a_router_of_another_version():
    """a checkout whose router was built of another version: the run ends at once with the reason and the command, where
    every step of a chain would have refused to start and the run said that no pass produced a board; a dry run, which
    routes nothing, does not ask"""
    print("a router of another version")
    ask = ("import runpy, sys, types; m = types.ModuleType('grid_router'); m.__version__ = '0.0.1'; "
           "sys.modules['grid_router'] = m; sys.argv = sys.argv[1:]; "
           "sys.path.insert(0, %r); runpy.run_path(sys.argv[0], run_name='__main__')" % os.path.dirname(SCRIPT))
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'routed.kicad_pcb')
        r = subprocess.run([sys.executable, '-X', 'utf8', '-c', ask, SCRIPT, BOARD, out], capture_output=True, text=True, timeout=600)
        said = r.stdout + r.stderr
        expect(r.returncode == 1 and 'version mismatch: installed=0.0.1' in said and 'python3 build_router.py' in said,
               f"it ends with the reason and the command (rc={r.returncode}, {said[-300:]!r})")
        expect('AUTOROUTE_' not in said and os.listdir(tmp) == [], f"nothing planned, nothing written ({os.listdir(tmp)})")
        r = subprocess.run([sys.executable, '-X', 'utf8', '-c', ask, SCRIPT, BOARD, out, '--dry-run'], capture_output=True, text=True,
                           timeout=600)
        expect(r.returncode == 0 and 'AUTOROUTE_PLAN' in r.stdout, f"a dry run plans as ever (rc={r.returncode}, {r.stderr[-300:]!r})")


def _connected(board):
    r = subprocess.run([sys.executable, '-X', 'utf8',
                        os.path.join(ROOT, 'py_router', 'check_connected.py'),
                        board], capture_output=True, text=True, timeout=600)
    return r.returncode, r.stdout + r.stderr


def _autoroute(*argv):
    return subprocess.run([sys.executable, '-X', 'utf8', SCRIPT, *argv],
                          capture_output=True, text=True, timeout=1800)


def test_run():
    print("end to end on splitflap_driver")
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'routed.kicad_pcb')
        r = _autoroute(BOARD, out)
        expect(r.returncode == 0, f"autoroute exits 0 (rc={r.returncode})")
        if r.returncode:
            print(r.stdout[-3000:], r.stderr[-3000:])
            return
        evidence(out, 'routed board')
        expect(os.path.exists(out[:-len('.kicad_pcb')] + '.kicad_pro'),
               "the routed board ships with its .kicad_pro")
        ev = _events(r.stdout)
        toks = [tok for tok, _ in ev]
        expect(toks and toks[0] == 'AUTOROUTE_PLAN' and toks[-1] == 'AUTOROUTE_SUMMARY',
               f"the plan comes first and the summary last ({toks[:2]} ... {toks[-1:]})")
        plan = ev[0][1]
        # the board declares no class: the standard tier, then the floor (#2021)
        expect([s['tag'] for s in plan['steps']]
               == ['planes', 'route', 'route_p2', 'route_floor_on', 'route_floor', 'route_floor_p2', 'route_on', 'route_last', 'vias', 'straight', 'route_again', 'rails', 'rings', 'ground', 'ground_finish',
                   'kicad_links'],
               f"the plan lists planes, route, the optional passes, the small vias' holes, the straight tracks, what is still open once more, the finishing step, their rings, the last ground, the ground as it ships, KiCad's last word and the floor "
               f"rung's ({plan['steps']})")
        expect(plan['rules']['clearance'] > 0 and plan['rules_why'],
               "the plan carries the design rules and where they came from")
        steps = [p for tok, p in ev if tok == 'AUTOROUTE_STEP']
        for row in plan['steps']:
            mine = [p['state'] for p in steps if p['tag'] == row['tag']]
            ended = [s for s in mine if s != 'running']
            expect(len(ended) == 1 and mine.count('running') == (0 if ended == ['skipped'] else 1),
                   f"{row['tag']}: one terminal state ({mine})")
        route = next(p for p in steps if p['tag'] == 'route' and p['state'] == 'done')
        expect(route.get('grade', {}).get('open') == 0 and route.get('kept') is True,
               f"the route pass carries its grade and that it was kept ({route.get('grade')})")
        skipped = [p for p in steps if p['state'] == 'skipped']
        expect(skipped and all(p.get('reason') for p in skipped),
               f"a skipped row says why ({skipped})")
        summ = ev[-1][1]
        # (the ground of the other layers and the ground as it ships are the last steps, after the finishing one: what names the
        # shipped step is written after them)
        def copper(path):
            with open(path, encoding='utf-8') as f:
                return sorted(re.findall(r'\((?:segment|via|arc)\s.*?\(uuid "[^"]*"\)', f.read(), re.S))
        # (that one needs a KiCad to fill the board with: without one it lays and changes nothing)
        expect(summ['final_tag'] == ('ground_finish' if any(p['tag'] == 'ground_finish' and p.get('kept') for p in steps) else 'ground') and summ['output'] == out
               and copper(os.path.join(out + '.autoroute', summ['final_step'])) == copper(out) != [],
               f"the summary names the step whose board shipped, and the output ({summ})")
        plan = json.load(open(out + '.autoroute/plan.json'))
        tags = [s['tag'] for s in plan['steps']]
        expect(tags[-4:] == ['rails', 'rings', 'ground', 'ground_finish'] and os.path.basename(plan['final']) == summ['final_step']
               and summ['steps'] == len(tags),
               f"plan.json has the last four steps and names the board ({tags}, {plan['final']}, {summ['steps']} steps)")
        expect(tags[0] == 'planes' and tags[1] == 'route',
               f"planes first, then route ({tags})")
        expect(plan['grade'] is not None and plan['grade']['open'] == 0,
               f"the shipped board's grade is recorded ({plan['grade']})")
        rc, text = _connected(out)
        expect(rc == 0, "check_connected: fully routed")
        if rc:
            print(text[-2000:])

        def laid(path):
            with open(path, encoding='utf-8') as f:
                return sorted(re.sub(r'\(uuid "[^"]*"\)', '', m[0]) for m in re.finditer(r'\((?:segment|via|arc)\s.*?\(uuid "[^"]*"\)', f.read(), re.S))

        fin = os.path.join(tmp, 'finished.kicad_pcb')
        r = _autoroute(out, fin, '--finish')
        expect(r.returncode == 0, f"--finish exits 0 (rc={r.returncode})")
        if r.returncode:
            print(r.stdout[-3000:], r.stderr[-3000:])
            return
        evidence(fin, 'finished board')
        fplan = json.load(open(fin + '.autoroute/plan.json'))
        expect([s['tag'] for s in fplan['steps']] == ['input', 'vias', 'straight', 'rails', 'rings', 'ground', 'ground_finish'],
               f"--finish on a fully connected board grades it and runs no route pass, and the last steps ({fplan['steps']})")

        def whole(path):
            with open(path, encoding='utf-8') as f:
                return f.read()
        expect(whole(fin) == whole(out), "...and leaves the board as it is, to the letter: a finished board stays so when it is finished again")
        # (told the board the chain started from, every track and pour of the run may change: a track may come straight that a step
        # after that one has made room for, as many vias as before, and from then on nothing moves)
        once, again = os.path.join(tmp, 'once.kicad_pcb'), os.path.join(tmp, 'again.kicad_pcb')
        r = _autoroute(out, once, '--finish', '--given', BOARD)
        r2 = _autoroute(evidence(once, 'the board finished once more'), again, '--finish', '--given', BOARD)
        vias = lambda path: [c for c in laid(path) if c.startswith('(via')]                       # noqa: E731
        expect(r.returncode == r2.returncode == 0 and vias(once) == vias(out) and _connected(once)[0] == 0
               and whole(evidence(again, 'and once again')) == whole(once), "...and with --given it stays so after one time more at the most")
        # the board the route step left, finished as an agent's chain is: the last steps are the chain's own, so is the copper
        r = _autoroute(evidence(os.path.join(out + '.autoroute', [s for s in plan['steps'] if s['tag'] == 'route'][0]['log'][:-len('.log')]
                                             + '.kicad_pcb'), 'the route step\'s board'), again, '--finish', '--given', BOARD)
        expect(r.returncode == 0 and laid(again) == laid(out), "--finish --given the board the chain started from: the whole chain's copper")
        r = _autoroute(BOARD, again, '--given', BOARD)
        expect(r.returncode == 2 and '--given goes with --finish' in r.stderr, "--given without --finish is refused")
        r = _autoroute(out, again, '--finish', '--given', BOARD + '.gone')
        expect(r.returncode == 2 and '--given: no board at' in r.stderr, "--given with a board that is not there is refused")
        expect([tuple(p) for p in fplan['analysis']['planes']] == [('GND', 'B.Cu')],
               f"--finish reads the poured plane from the board's pours, and none that was poured last for one ({fplan['analysis']['planes']})")
        expect(_connected(fin)[0] == 0, "check_connected: still fully routed")

        print("input inside the output's work directory, stale sibling at the output")
        inner = [s for s in plan['steps'] if s['tag'] == 'route'][0]['log']
        inner = os.path.join(out + '.autoroute', inner[:-len('.log')] + '.kicad_pcb')
        evidence(inner, 'step board inside the work directory')
        stale = out[:-len('.kicad_pcb')] + '.kicad_dru'
        open(stale, 'w').write('(version 1)\n(rule stale (constraint clearance (min 5mm)))\n')
        lacks = out[:-len('.kicad_pcb')] + '.design-brief.json'
        open(lacks, 'w').write('{}\n')
        r = _autoroute(inner, out, '--finish')
        expect(r.returncode == 0 and 'Traceback' not in r.stdout + r.stderr,
               f"a board inside <output>.autoroute/ is staged before the directory is cleared (rc={r.returncode})")
        if r.returncode:
            print(r.stdout[-3000:], r.stderr[-3000:])
            return
        expect(not os.path.exists(lacks), "a sibling the shipped board lacks is removed")
        expect(whole(evidence(stale, "the shipped board's rules")).count('(rule ') == 1 and EDGE_RULE in whole(stale),
               "...and its own rules file, with the rule at the board's edge, takes the place of the one that stood there")
        expect(_connected(out)[0] == 0, "check_connected: the re-shipped board is fully routed")


def with_three_passes(test):
    """The loop over a rung's passes holds for any number of them: with three its budget and its ranking have more to
    decide than with the two the chain runs."""
    ships, AP.ROUTE_PASSES = AP.ROUTE_PASSES, 3
    try:
        test()
    finally:
        AP.ROUTE_PASSES = ships


def main():
    test_glob()
    test_fanout_parts()
    test_analyze()
    test_kept_pours()
    test_lattice_plan()
    with_three_passes(test_passes)
    with_three_passes(test_route_groups)
    test_plane_layers()
    test_effort_factor()
    test_a_router_of_another_version()
    with_three_passes(test_skip_reasons)
    test_step_events()
    test_failed_run()
    test_no_route_pass_finished()
    test_a_failed_step_is_named()
    test_run()
    if FAILS:
        print(f"FAIL: {len(FAILS)} check(s)")
        return 1
    print("PASS: autoroute")
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
