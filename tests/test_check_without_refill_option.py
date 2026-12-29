#!/usr/bin/env python3
"""KiCad's own check answers where its command line cannot fill the pours.

The router asks KiCad which nets are still open (kicad_oracle.kicad_unconnected:
the end of a route step, the Autorouter's last line, check_connected). It ran
`kicad-cli pcb drc --refill-zones`. KiCad 9's kicad-cli refuses that option
("Unknown argument: --refill-zones", exit 1), so under KiCad 9 the question was
never answered, and nothing said so.

A board whose file has no fill, with two GND pads that only their pour joins and
a net SIG that nothing joins, is checked by the installed kicad-cli and by the
same one behind a script that refuses the option as KiCad 9's does. Both must
name SIG alone; and the script must refuse, or this asks nothing.

KiCad 9.0.0's report calls a pad "PTH pad 2", without its net (9.0.1 on says
"PTH pad 2 [SIG] of J1"). Such a report is no answer; read as "nothing is open"
it would pass every open net.

One function runs that check (kicad_oracle.refilled_drc), and everything that puts
a board with pours to it asks there: the way round the option had been built into
the router's own question alone, and py_tools/kicad_unconnected.py, the bus chain's
grade and the stress grader went on without an answer under KiCad 9. So each is
asked with the script too, and no other line of the tools may name the option.

Needs kicad-cli and KiCad's python; without either it skips (77).

    python3 tests/test_check_without_refill_option.py
"""
import ast
import glob
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

RUN_ALL_TIMEOUT = 300
FAILS = []

BOARD = '''(kicad_pcb (version 20240108) (generator "test")
  (general (thickness 1.6))
  (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user))
  (setup (pad_to_mask_clearance 0))
  (net 0 "") (net 1 "GND") (net 2 "SIG")
%s
  (zone (net 1) (net_name "GND") (layer "B.Cu") (uuid "0a000000-0000-4000-8000-000000000009") (hatch edge 0.5)
    (connect_pads yes (clearance 0.3)) (min_thickness 0.25) (filled_areas_thickness no)
    (fill yes (thermal_gap 0.3) (thermal_bridge_width 0.3))
    (polygon (pts (xy 1 1) (xy 29 1) (xy 29 19) (xy 1 19))))
  (gr_rect (start 0 0) (end 30 20) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts"))
)
'''
PART = '''  (footprint "t:TH" (layer "F.Cu") (uuid "0a000000-0000-4000-8000-00000000000%d") (at %g 10)
    (property "Reference" "J%d" (at 0 0) (layer "F.SilkS") (uuid "0b000000-0000-4000-8000-00000000000%d"))
    (pad "1" thru_hole circle (at 0 0) (size 1.6 1.6) (drill 0.8) (layers "*.Cu") (net 1 "GND")
      (uuid "0c000000-0000-4000-8000-00000000000%d"))
    (pad "2" thru_hole circle (at 0 4) (size 1.6 1.6) (drill 0.8) (layers "*.Cu") (net 2 "SIG")
      (uuid "0d000000-0000-4000-8000-00000000000%d")))'''

# kicad-cli as KiCad 9 has it: the option refused, all else done
NINE = '''#!%s
import subprocess, sys
if '--refill-zones' in sys.argv:
    print('Unknown argument: --refill-zones\\nUsage: drc [--help] [--output OUTPUT_FILE] INPUT_FILE')
    sys.exit(1)
rc = subprocess.run([%r] + sys.argv[1:]).returncode
if %d:
    import re
    out = sys.argv[sys.argv.index('-o') + 1]
    with open(out, encoding='utf-8') as f:
        text = f.read()
    with open(out, 'w', encoding='utf-8') as f:
        f.write(re.sub(r'(pad \\w+) \\[[^"]*', r'\\1', text))
sys.exit(rc)
'''


def check(name, cond, detail=''):
    if not cond:
        FAILS.append(name)
    print(('  PASS ' if cond else '  FAIL ') + name + (f'  {detail}' if detail else ''))


#: The functions that hand KiCad's command line the option: the check, and the fill of a board where no python has pcbnew (KiCad 10 and later alone)
MAY_NAME_IT = {('py_router/kicad_oracle.py', 'refilled_drc'), ('py_router/kicad_exact_fill.py', '_refill_by_cli')}


def who_names_the_option():
    """[(file, function)] of the tools' code that names --refill-zones, in a program's arguments and not in a sentence"""
    out = []
    for path in sorted(p for d in ('py_router', 'py_placer', 'py_tools', 'awx', 'kicad_routing_plugin', 'tests/stress') for p in glob.glob(os.path.join(ROOT, d, '**', '*.py'), recursive=True)) + [
            os.path.join(ROOT, 'check_complete.py')]:
        with open(path, encoding='utf-8') as f:
            text = f.read()
        if '--refill-zones' not in text:
            continue
        tree = ast.parse(text)
        inside = {}
        for fn in ast.walk(tree):
            if isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
                for n in ast.walk(fn):
                    inside[id(n)] = fn.name
        out += [(os.path.relpath(path, ROOT).replace(os.sep, '/'), inside.get(id(n), '')) for n in ast.walk(tree) if isinstance(n, ast.Constant) and n.value == '--refill-zones']
    return out


def the_others(board, cli, folder):
    """how many links each other tool that asks KiCad's check says are open on BOARD, with the kicad-cli CLI: {tool: its answer}"""
    code = '''import sys
sys.path[:0] = [%r + '/' + d for d in ('py_router', 'tests/stress', 'awx')]
board, out = sys.argv[1:]
import kicad_drc_compare, chain_after_bus, ground_finish
rows, error = kicad_drc_compare.run_kicad_drc(board)
print('the stress grader:', 'answered' if error is None else error)
print('the grade of the bus chain:', chain_after_bus.grade(board, out).get('kc_unconnected_items'))
with open(board, encoding='utf-8') as f:
    print("the ground's last step:", ground_finish.Said(f.read(), board, ['GND']).open)
''' % ROOT
    env = dict(os.environ, KICAD_CLI=cli)
    r = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(ROOT, 'py_tools', 'kicad_unconnected.py'), board], capture_output=True, text=True, env=env)
    said = {'kicad_unconnected.py': next((l.split(':', 1)[1].strip() for l in r.stdout.splitlines() if l.startswith('KICAD_UNCONNECTED:')), r.stdout[-200:] + r.stderr[-200:])}
    r = subprocess.run([sys.executable, '-X', 'utf8', '-c', code, board, os.path.join(folder, 'g.json')], capture_output=True, text=True, env=env)
    for who in ('the stress grader', 'the grade of the bus chain', "the ground's last step"):
        said[who] = next((l.split(':', 1)[1].strip() for l in r.stdout.splitlines() if l.startswith(who + ':')), 'broke off: ' + r.stderr[-300:])
    return said


def main():
    named = who_names_the_option()
    check('every tool that asks KiCad about a board with pours asks by kicad_oracle.refilled_drc', set(named) == MAY_NAME_IT, str(sorted(set(named) - MAY_NAME_IT) or named))
    import kicad_oracle
    from kicad_exact_fill import find_kicad_python
    cli = kicad_oracle.find_kicad_cli(warn=False)
    if cli is None or find_kicad_python() is None:
        print("SKIP: needs kicad-cli and KiCad's python")
        return 77
    if os.name == 'nt':
        print('SKIP: a script stands in for kicad-cli, which Windows does not start')
        return 77
    with tempfile.TemporaryDirectory(prefix='t_norefill_') as d:
        board = os.path.join(d, 'b.kicad_pcb')
        with open(board, 'w', encoding='utf-8') as f:
            f.write(BOARD % '\n'.join(PART % (i, x, i, i, i, i) for i, x in ((1, 5), (2, 25))))
        nine, first = os.path.join(d, 'kicad-cli-of-nine'), os.path.join(d, 'kicad-cli-of-9.0.0')
        for path, nameless in ((nine, 0), (first, 1)):
            with open(path, 'w', encoding='utf-8') as f:
                f.write(NINE % (sys.executable, cli, nameless))
            os.chmod(path, 0o755)
        r = subprocess.run([nine, 'pcb', 'drc', board, '--refill-zones'], capture_output=True, text=True)
        check('the stand-in refuses the option', r.returncode == 1 and 'Unknown argument: --refill-zones' in r.stdout, r.stdout[:60])
        version = kicad_oracle.kicad_cli_version(cli)
        print(f'  (KiCad {version})')
        for who, c in (("the installed kicad-cli", cli), ("one that refuses --refill-zones", nine)):
            with open(board, encoding='utf-8') as f:
                before = f.read()
            links = kicad_oracle.kicad_unconnected(board, c)
            if version != '9.0.0':
                check(f'{who}: SIG alone is open, the pour joins GND', links is not None and [l[0] for l in links] == ['SIG'], str(links))
            if version != '9.0.0':
                # (a folder of its own each time: a grade that got no report must not find the last one's)
                for tool, said in the_others(board, c, tempfile.mkdtemp(dir=d)).items():
                    check(f'{who}: {tool} has an answer', said in ('1', 'answered'), said)
            with open(board, encoding='utf-8') as f:
                check(f'{who}: the board asked about is untouched', f.read() == before)
        links = kicad_oracle.kicad_unconnected(board, first)
        check("a report that does not name the pads' nets is no answer", links is None, str(links))
    print('\nFAILED: ' + ', '.join(FAILS) if FAILS else '\nALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
