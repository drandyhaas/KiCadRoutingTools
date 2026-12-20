#!/usr/bin/env python3
"""Run the IPC parity gates against a REAL headless KiCad (`kicad-cli
api-server`, KiCad 11+) instead of the fake board.

Every gate here reaches "the live board" through
`fake_ipc_board.install(path)`. With `KRT_IPC_API_SERVER` naming a kicad-cli
that has `api-server`, `install` starts that server on the gate's own board
(`kicad-cli api-server --socket <tmp> <board>`), connects the adapter to it
and hands back the live kipy board; the gate's server is stopped when the
next `install` starts one, and at exit. So the dialog, the plan executor, the
REAL kipy builder (`build_pcb_data_from_board`) and every commit run against
KiCad itself, headless -- no GUI, no display -- which is what the fake board
cannot show: the server's own net order, refusals, enum names, fills.

What this runner does:

  1. smoke: starts the server on the in-repo splitflap board, builds its
     PCBData through the live adapter and the real builder, checks every net
     carries the id the CLI's parse gives it, and stops the server -- the
     lane is not run on a server that does not come up;
  2. runs each IPC gate (a gate whose source installs the fake board, runs a
     headless plan or builds the dialog; --all for every gate) one at a time under --python (an
     interpreter with wx and kicad-python), with the server switch, an
     isolated KiCad config / documents / cache home (KiCad 11's preferences
     never touch another version's), and KICAD_CLI set to that kicad-cli;
  3. reports PASS (0), declared SKIP (77, listed apart, NOT a pass) and FAIL
     (anything else, or killed past --timeout) with each failure's last log
     lines, and names the gates that never opened a live board (they did
     their work elsewhere -- re-exec'd into a KiCad python with pcbnew, say --
     so their verdict says nothing about the server).

    python3 tests/gui_parity/run_api_server_lane.py \\
        --kicad-cli /path/to/KiCad.app/Contents/MacOS/kicad-cli \\
        --python /path/to/venv/bin/python [--filter 1698 666] [--log-dir DIR]

Exit 0 when no gate failed, 1 when one did, 2 when the smoke failed.
"""
import argparse
import os
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
SMOKE_BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')
LIVE_MARK = 'FakeIpcBoard: LIVE'

SMOKE = r"""
import os, shutil, sys, tempfile
repo, board = sys.argv[1], sys.argv[2]
sys.path[:0] = [repo, os.path.join(repo, 'py_router'), os.path.join(repo, 'tests', 'gui_parity')]
d = tempfile.mkdtemp(prefix='krt_lane_smoke_')
src = os.path.join(d, os.path.basename(board))
shutil.copy(board, src)
import fake_ipc_board as F
import kicad_parser as KP
live = F.install(src)
pcb = KP.build_pcb_data_from_board(live._board)
text = KP.parse_kicad_pcb(src)
want = {n.name: i for i, n in text.nets.items() if n.name}
got = {n.name: i for i, n in pcb.nets.items() if n.name}
print('SMOKE nets', len(got), 'of', len(want), 'footprints', len(pcb.footprints),
      'of', len(text.footprints), 'pads', sum(len(f.pads) for f in pcb.footprints.values()))
ok = got == want and len(pcb.footprints) == len(text.footprints)
print('SMOKE net ids as the CLI parse:', got == want)
F._stop_live()
shutil.rmtree(d, ignore_errors=True)
sys.exit(0 if ok else 1)
"""


def ipc_gates(paths, every):
    if every:
        return paths
    out = []
    for p in paths:
        with open(p, encoding='utf-8', errors='replace') as fh:
            src = fh.read()
        # a gate that drives the plugin: through the fake board, a headless
        # plan (run_plan / replay_plan_vs_run), or the dialog itself
        if any(k in src for k in ('fake_ipc_board', 'headless_plan', 'run_plan(',
                                  'run_plan.py', 'replay_plan_vs_run',
                                  'routing_dialog')):
            out.append(p)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--kicad-cli', default=os.environ.get('KICAD11_CLI'),
                    help="a kicad-cli with `api-server` (KiCad 11+); "
                         "default $KICAD11_CLI")
    ap.add_argument('--python', default=sys.executable,
                    help='the interpreter the gates run under (wx + kicad-python)')
    ap.add_argument('--filter', nargs='*', default=[])
    ap.add_argument('--all', action='store_true',
                    help='every gate, not only those that open a board through the fake')
    ap.add_argument('--timeout', type=float, default=1800)
    ap.add_argument('--log-dir', default=None)
    ap.add_argument('--home', default=None,
                    help='KiCad config/documents/cache home (default: a fresh temp dir)')
    args = ap.parse_args()

    if not args.kicad_cli or not os.path.exists(args.kicad_cli):
        print('ERROR: --kicad-cli (or $KICAD11_CLI) must name a kicad-cli with api-server')
        return 2
    # the isolated home BEFORE the first kicad-cli call: any run of it
    # creates its version's preferences in the user's own config otherwise
    home = args.home or tempfile.mkdtemp(prefix='krt_k11_home_')
    for sub in ('config', 'docs', 'cache'):
        os.makedirs(os.path.join(home, sub), exist_ok=True)
    os.environ.update({
        'KICAD_CONFIG_HOME': os.path.join(home, 'config'),
        'KICAD_DOCUMENTS_HOME': os.path.join(home, 'docs'),
        'KICAD_CACHE_HOME': os.path.join(home, 'cache'),
    })
    h = subprocess.run([args.kicad_cli, 'api-server', '--help'],
                       capture_output=True, text=True)
    if 'api-server' not in (h.stdout + h.stderr):
        print(f'ERROR: {args.kicad_cli} has no api-server (KiCad 11+ needed)')
        return 2
    os.environ.update({
        'KRT_IPC_API_SERVER': os.path.abspath(args.kicad_cli),
        'KICAD_CLI': os.path.abspath(args.kicad_cli),
    })
    ver = subprocess.run([args.kicad_cli, 'version'], capture_output=True,
                         text=True).stdout.strip()
    print(f'kicad-cli {ver} ({args.kicad_cli}); gates under {args.python}; '
          f'KiCad home {home}', flush=True)

    t0 = time.monotonic()
    r = subprocess.run([args.python, '-c', SMOKE, REPO, SMOKE_BOARD],
                       capture_output=True, text=True, timeout=600)
    print((r.stdout + r.stderr).strip()[-1500:])
    if r.returncode != 0:
        print(f'SMOKE FAILED (exit {r.returncode}): the lane is not run')
        return 2
    print(f'smoke ok ({time.monotonic() - t0:.0f}s)\n', flush=True)

    sys.path.insert(0, HERE)
    import run_gui_parity as G
    paths = ipc_gates(G.gates(args.filter), args.all)
    log_dir = args.log_dir or tempfile.mkdtemp(prefix='api_lane_')
    os.makedirs(log_dir, exist_ok=True)
    # run_gui_parity.run_one runs a gate under sys.executable
    sys.executable = args.python
    passed, skipped, failed, offline = [], [], [], []
    for path in paths:
        name = os.path.basename(path)[:-3]
        log = os.path.join(log_dir, name + '.log')
        mark = log + '.live'
        if os.path.exists(mark):
            os.remove(mark)
        # fake_ipc_board._install_live records each live board it opens here,
        # child processes included (their output may not reach the log)
        os.environ['KRT_IPC_LIVE_LOG'] = mark
        rc, secs = G.run_one(path, args.timeout, log)
        with open(log, encoding='utf-8', errors='replace') as fh:
            text = fh.read()
        live = LIVE_MARK in text or os.path.exists(mark)
        if not live:
            offline.append(name)
        if rc == 0:
            verdict = 'PASS'
            passed.append(name)
        elif rc == 77:
            verdict = 'SKIP'
            skipped.append(name)
        else:
            verdict = 'TIMEOUT' if rc is None else f'FAIL rc={rc}'
            tail = [ln for ln in text.strip().splitlines() if ln.strip()][-3:]
            failed.append((name, verdict, tail))
        print(f'  {verdict:<12} {name}  ({secs:.0f}s){"" if live else "  [no live board]"}',
              flush=True)

    print(f'\n{len(passed)} passed, {len(failed)} failed, {len(skipped)} declared '
          f'SKIP (asserted nothing) of {len(paths)}; {len(paths) - len(offline)} opened '
          f'a live board; logs: {log_dir}')
    for name, verdict, tail in failed:
        print(f'  {verdict}: {name}')
        for ln in tail:
            print(f'      {ln[:200]}')
    if offline:
        print('never opened a live board: ' + ', '.join(offline))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
