"""#1316: the bus step's OUT carries the board's own siblings.

route_bus handed OUT on with its .kicad_pro alone: the work boards on the way
(flow_frame's turn, the whole route's best round) copied only the project and
the ladder, so OUT lost the board's .kicad_dru -- KiCad and check_drc then
graded it without the length windows its rules declare -- and its design brief.

Two rows:
  * flow_frame.turn_file carries every copy_board.SIBLING_EXTS file (fast).
  * the step end to end on a small generated bus (awx/synth_bus.py, about a
    minute, one routing process): OUT.kicad_dru is beside OUT, the step laid
    tracks on nets the length rule names, and check_drc on OUT reads the length
    rule's rows. The tracks are asserted because rows measured on nets the step
    left unrouted would pass the check without testing it. The step's own word
    on that rule's group (#1363) is asserted beside them.
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
for d in ('', 'py_router', 'py_tools', 'awx'):
    sys.path.insert(0, os.path.join(ROOT, d) if d else ROOT)
from run_utils import evidence

SYNTH = os.path.join(ROOT, 'awx', 'synth_bus.py')
DRU = '(version 1)\n(rule "bus"\n  (condition "A.NetName == \'SYN*\'")\n  (constraint length (max 1mm)))\n'


def test_turn_file_carries_every_sibling():
    import flow_frame
    from copy_board import SIBLING_EXTS
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, 'a.kicad_pcb')
        shutil.copyfile(os.path.join(ROOT, 'kicad_files', 'splitflap_driver.kicad_pcb'), src)
        for ext in tuple(SIBLING_EXTS) + ('.ladder.txt',):
            with open(os.path.join(tmp, 'a' + ext), 'w', encoding='utf-8') as f:
                f.write('x\n')
        dst = os.path.join(tmp, 'b.kicad_pcb')
        flow_frame.turn_file(src, dst, 1, 100.0, 100.0)
        missing = [e for e in tuple(SIBLING_EXTS) + ('.ladder.txt',)
                   if not os.path.isfile(os.path.join(tmp, 'b' + e))]
        assert not missing, f'turn_file dropped siblings {missing}'


def test_route_bus_out_keeps_the_rules_file():
    with tempfile.TemporaryDirectory() as tmp:
        src = os.path.join(tmp, 'syn.kicad_pcb')
        subprocess.run([sys.executable, '-B', '-X', 'utf8', SYNTH, src, '--pattern', 'sorted', '--k', '12',
                        '--cols', '7', '--depth', '4', '--copper', '4'],
                       check=True, capture_output=True, cwd=ROOT)
        evidence(src, 'the generated bus board')
        with open(os.path.join(tmp, 'syn.kicad_dru'), 'w', encoding='utf-8') as f:
            f.write(DRU)
        out = os.path.join(tmp, 'bus', 'syn_bus.kicad_pcb')
        r = subprocess.run([sys.executable, '-B', '-X', 'utf8', os.path.join(ROOT, 'awx', 'route_bus.py'),
                            src, out, '--inproc', '--bus', 'SU1:SD1',
                            '--clearance-ceiling', '0.1', '--track-width', '0.1',
                            '--via-size', '0.35', '--via-drill', '0.15'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
        assert r.returncode == 0, (r.returncode, (r.stdout + r.stderr)[-1500:])
        evidence(out, 'the bus step output')
        dru = out[:-len('.kicad_pcb')] + '.kicad_dru'
        assert os.path.isfile(dru), 'OUT.kicad_dru is not beside OUT'
        with open(dru, encoding='utf-8') as f:
            text = f.read()
        # (the rule at the board's edge that a step may write stands before the board's own)
        assert text.startswith('(version 1)\n') and text.endswith(DRU.split('\n', 1)[1]), text
        import contextlib
        import io
        from kicad_parser import parse_kicad_pcb
        with contextlib.redirect_stdout(io.StringIO()):
            pcb = parse_kicad_pcb(out)
        named = {s_.net_id for s_ in pcb.segments
                 if pcb.nets.get(s_.net_id) and pcb.nets[s_.net_id].name.startswith('SYN')}
        assert named, 'the step laid no track on a net the length rule names'
        g = subprocess.run([sys.executable, '-B', '-X', 'utf8',
                            os.path.join(ROOT, 'py_router', 'check_drc.py'), out, '--clearance-margin', '0.1'],
                           capture_output=True, text=True, encoding='utf-8', errors='replace', cwd=ROOT)
        assert 'Length rules' in g.stdout, g.stdout[-800:]
        # (#1363: ...and the step says the rule's group itself, net by net, as check_drc grades it: on its console and in its summary)
        import json
        import re
        with open(evidence(os.path.join(tmp, 'bus', 'syn_bus.bus', 'summary.json'), 'the step summary'), encoding='utf-8') as f:
            said = json.load(f)['length_groups']
        rows = int(re.search(r'(\d+) out of range', g.stdout)[1])
        assert [x['rule'] for x in said] == ['bus'] and rows and len(said[0]['over']) == rows and not said[0]['lacks'], (rows, said)
        assert "route_bus: lengths, rule 'bus' (0 to 1 mm)" in r.stdout and f'{rows} too long by: ' in r.stdout, r.stdout[-1500:]


if __name__ == '__main__':
    test_turn_file_carries_every_sibling()
    print('turn_file ok')
    test_route_bus_out_keeps_the_rules_file()
    print('ok')
