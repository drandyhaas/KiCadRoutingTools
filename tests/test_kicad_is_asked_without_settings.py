#!/usr/bin/env python3
"""A kicad-cli that checks or fills a board finds none of the user's settings (kicad_oracle.check_env).

From KiCad 10 on it loads every footprint library of the user's list beside each check, on all processors: most of the work of a question
about a small board, and a chain asks many. No check that is read here needs a library.

1. each of the tools' three starts of a check gets the same empty folder for its settings, the rest of the environment as it is, and the
   folder is gone when the tool has ended;
2. with a KiCad: its answers about a board with a fault, an open net and a pour are the same with the user's settings and without;
3. a board asked for its open links alone has every other check off that a project written by KiCad 9 or 10 names.

  python3 tests/test_kicad_is_asked_without_settings.py          (part 2 only where there is a kicad-cli)
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, 'py_router'), os.path.join(ROOT, 'tests')]
BAD = []

#: a kicad-cli that says where its settings would be, and what is there
STAND_IN = '''import json, os, sys
if sys.argv[1:] == ['version']:
    print('10.0.0')
    sys.exit()
home = os.environ.get('KICAD_CONFIG_HOME')
with open(%r, 'a') as f:
    f.write(json.dumps([home, os.listdir(home) if home and os.path.isdir(home) else None, os.environ.get('OF_THE_CALLER')]) + '\\n')
'''
ASKED = '''import sys
sys.path[:0] = [%r]
import dru_load, kicad_exact_fill, kicad_oracle
cli, board = sys.argv[1:]
kicad_oracle.refilled_drc(cli, board, board + '.json', 60)
kicad_oracle.find_kicad_cli = lambda warn=True: cli
kicad_exact_fill._filled_by_kicad(board, board)
dru_load._find_cli = lambda: cli
dru_load.cache_dir = lambda: board + '_cache'
dru_load.kicad_loads_dru('(version 1)\\n(rule "a" (constraint clearance (min 0.2mm)))\\n', board)
''' % os.path.join(ROOT, 'py_router')


def check(what, ok, detail=''):
    print(('  PASS ' if ok else '  FAIL ') + what + (f'  {detail}' if detail and not ok else ''))
    if not ok:
        BAD.append(what)


#: (a track of SIG over the pad of GND)
FAULT = '\n  (segment (start 5 14) (end 5 10) (width 0.2) (layer "F.Cu") (net 2) (uuid "0e000000-0000-4000-8000-000000000001"))'


def board_in(folder):
    from test_check_without_refill_option import BOARD, PART
    path = os.path.join(folder, 'b.kicad_pcb')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(BOARD % ('\n'.join(PART % (i, x, i, i, i, i) for i, x in ((1, 5), (2, 25))) + FAULT))
    return path


def main():
    with tempfile.TemporaryDirectory(prefix='t_settings_') as d:
        board, told = board_in(d), os.path.join(d, 'told')
        cli = os.path.join(d, 'cli.py')
        with open(cli, 'w', encoding='utf-8') as f:
            f.write(f'#!{sys.executable}\n' + STAND_IN % told)
        os.chmod(cli, 0o755)
        if os.name == 'nt':
            print('  (a script stands in for kicad-cli, which Windows does not start: part 1 is not asked)')
        else:
            r = subprocess.run([sys.executable, '-X', 'utf8', '-c', ASKED, cli, board], capture_output=True, text=True,
                               env=dict(os.environ, KICAD_CONFIG_HOME=os.path.join(d, 'of_the_user'), OF_THE_CALLER='kept'))
            with open(told) as f:
                homes = [json.loads(line) for line in f]
            check('1. three starts, one empty folder', r.returncode == 0 and len(homes) == 3 and len({h for h, *_x in homes}) == 1
                  and all(its == [] for _h, its, _c in homes), (r.stderr[-400:], homes))
            check('1. ...which is not the user\'s, and gone in the end', homes and homes[0][0] != os.path.join(d, 'of_the_user') and not os.path.exists(homes[0][0]), homes)
            check('1. ...and the rest of the environment as it was', homes and all(c == 'kept' for *_x, c in homes), homes)
        import kicad_oracle
        real = kicad_oracle.find_kicad_cli(warn=False)
        if real is None:
            print('  (no kicad-cli: part 2 is not asked)')
        else:
            said, own, e = [], kicad_oracle.check_env, os.path.join(d, 'e')       # (part 1 has turned the checks of its board's project off)
            os.mkdir(e)
            for env in (own, lambda: dict(os.environ)):
                kicad_oracle.check_env = env
                try:
                    kicad_oracle.refilled_drc(real, board_in(e), os.path.join(e, 'o.json'), 120)
                finally:
                    kicad_oracle.check_env = own
                with open(os.path.join(e, 'o.json'), encoding='utf-8') as f:
                    got = json.load(f)
                # (which of the items at one end of a missing link it names changes from one run to the next)
                said.append(sorted((v['type'], v['description']) for k in ('violations', 'unconnected_items') for v in got[k] if not v['type'].startswith('lib_footprint')))
            check('2. KiCad says the same without the settings', said[0] == said[1] and {'unconnected_items', 'shorting_items'} <= {t for t, _d in said[0]}, said)
        fixtures = os.path.join(ROOT, 'tests', 'fixtures')
        for name in ('bus_boards/zynq', 'bus_boards/h616', '1067/u30_crop'):
            path = os.path.join(d, os.path.basename(name) + '.kicad_pro')
            shutil.copyfile(os.path.join(fixtures, name + '.kicad_pro'), path)
            kicad_oracle.quiet_checks(path)
            with open(path, encoding='utf-8') as f:
                its = json.load(f)['board']['design_settings']['rule_severities']
            on = sorted(k for k, v in its.items() if v != 'ignore')
            check(f'3. {os.path.basename(name)}: of {len(its)} checks one is on, the open links\'', on == ['unconnected_items'], on)
    print('\nFAILED: ' + ', '.join(BAD) if BAD else '\nALL PASS')
    return 1 if BAD else 0


if __name__ == '__main__':
    sys.exit(main())
