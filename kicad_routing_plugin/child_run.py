"""
KiCad Routing Tools - a CLI script run as a child of KiCad's process.

The Autorouter and Bus tabs run a CLI (autoroute.py, awx/route_bus.py) on a
SNAPSHOT of the open board, in a work folder of their own, and read what it
prints while it runs. The pieces both use:

  snapshot_board   the live board saved to WORKDIR/input.kicad_pcb, with the
                   board file's project siblings (.kicad_pro, .kicad_dru, ...)
  stop_tree        the child ended with every process it started, whatever
                   group each is in: SIGTERM, then SIGKILL; taskkill /T on
                   Windows
  ChildProcess     Popen in its own process group, a reader thread queueing
                   its output (kept whole in a log file), drained by the
                   tab's wx timer; Stop is stop_tree
  child_env        the environment a child python starts with: KiCad's,
                   unbuffered, less the variables that point an interpreter
                   at KiCad's own library when the python is another one
  progress_env     an environment with KICAD_PROGRESS_LINES on: the CLI
                   prints its engine's progress as KRT_PROGRESS lines
  ProgressTail     a running step's log file followed for its latest
                   KRT_PROGRESS line (the Autorouter tab's steps)

Nothing here imports wx: the tabs own the UI.
"""

import os
import queue
import shutil
import signal
import subprocess
import threading
import time

#: The environment a python of the user's own choosing must not inherit from
#: KiCad's: these point an interpreter at KiCad's own library.
FOREIGN_PYTHON_VARS = ('PYTHONHOME', 'PYTHONPATH', 'PYTHONEXECUTABLE', '__PYVENV_LAUNCHER__',
                       'PYTHONSTARTUP')


def child_env(python, own_python):
    """os.environ for a child run under PYTHON, unbuffered; when PYTHON is not
    OWN_PYTHON (the one KiCad runs plugins with) without FOREIGN_PYTHON_VARS.
    The Bus tab's step and the Fanout tab's QFN lattice start with it."""
    env = dict(os.environ, PYTHONUNBUFFERED='1')
    if os.path.normcase(os.path.abspath(python)) != os.path.normcase(os.path.abspath(own_python)):
        for k in FOREIGN_PYTHON_VARS:
            env.pop(k, None)
    return env


def progress_env(env):
    """ENV with the KICAD_PROGRESS_LINES knob on: a CLI run under it prints its
    engine's progress reports as KRT_PROGRESS lines (progress_stages), which a
    tab reads (progress_stages.parse_line) for its status line and its bar."""
    return dict(env, KICAD_PROGRESS_LINES='1')


class ProgressTail:
    """A running CLI's log file followed for its progress: each poll reads the
    whole lines written since the last and keeps the latest KRT_PROGRESS
    report. `report` is (current, total, label) or None."""

    def __init__(self, path):
        self.path = path
        self.offset = 0
        self.report = None
        self._part = ''

    def poll(self):
        """Read what the run wrote since the last poll; True when its latest
        progress report changed."""
        try:
            from progress_stages import parse_line
            with open(self.path, encoding='utf-8', errors='replace') as fh:
                fh.seek(self.offset)
                text = fh.read()
                self.offset = fh.tell()
        except (OSError, ImportError):
            return False
        text = self._part + text
        lines = text.split('\n')
        self._part = lines.pop()
        got = None
        for ln in lines:
            r = parse_line(ln)
            if r is not None:
                got = r
        if got is None or got == self.report:
            return False
        self.report = got
        return True


def snapshot_board(workdir, board_filename, name='input.kicad_pcb'):
    """Write the open board to WORKDIR/NAME with its project siblings;
    returns the path, or raises. The live board (kipy's save_as over IPC)
    when KiCad is connected, else the board file."""
    staged = os.path.join(workdir, name)
    try:
        from copy_board import SIBLING_EXTS
    except Exception:                                       # noqa: BLE001
        SIBLING_EXTS = ('.kicad_pro', '.kicad_prl', '.kicad_dru',
                        '.design-brief.json')
    snapped = False
    if os.environ.get("KICAD_API_SOCKET"):
        # The live board, which may be newer than its file: kipy's save_as
        # (SaveCopyOfDocument) writes a copy and leaves the user's file and
        # the editor's association alone. The records ride the project
        # sibling copied below (tool_records reads the newer copy), so a
        # KiCad that drops the board's property at save (#1906) loses
        # nothing here. (The Autorouter tab snapshots the same way.)
        try:
            from kicad_ipc_adapter import save_board_snapshot
            save_board_snapshot(staged)
            snapped = True
        except Exception as e:                              # noqa: BLE001
            print(f"(live board snapshot failed: {e}; routing the saved file)")
    if snapped:
        pass
    elif board_filename and os.path.isfile(board_filename):
        shutil.copyfile(board_filename, staged)
    else:
        raise RuntimeError("no open board and no board file to route")
    if board_filename:
        stem = os.path.splitext(os.path.abspath(board_filename))[0]
        base = os.path.splitext(staged)[0]
        for ext in SIBLING_EXTS:
            if os.path.isfile(stem + ext):
                shutil.copyfile(stem + ext, base + ext)
    return staged


def process_tree(pid):
    """PID and every process it started, itself or through another, as they
    stand now. By their parents, not by their group: a CLI may give a stage a
    session of its own (the bus step its captures), which no signal to the
    group reaches, and once its parent is gone nothing says whose it was."""
    kids = {}
    try:
        for line in subprocess.run(['ps', '-Ao', 'pid=,ppid='], capture_output=True,
                                   text=True).stdout.splitlines():
            p, parent = line.split()
            kids.setdefault(int(parent), []).append(int(p))
    except (OSError, ValueError):
        pass
    tree = [pid]
    for p in tree:
        tree += kids.get(p, ())
    return tree


def stop_tree(proc, grace=3.0):
    """PROC ended with every process it started (process_tree): SIGTERM now,
    and SIGKILL GRACE seconds on to whatever is left -- sent by a thread of
    its own, since a tab stops looking at its child when the child itself has
    ended. GRACE 0: SIGKILL now. Windows: taskkill /T /F."""
    if proc is None or proc.poll() is not None:
        return
    if os.name == 'nt':
        try:
            subprocess.run(['taskkill', '/T', '/F', '/PID', str(proc.pid)],
                           capture_output=True)
        except OSError:
            pass
        return
    tree = process_tree(proc.pid)

    def send(sig):
        """SIG to the whole tree; whether any of it was there to get it"""
        there = False
        for kill, pid in [(os.kill, p) for p in tree] + [(os.killpg, proc.pid)]:
            try:
                kill(pid, sig)
                there = True
            except OSError:
                pass
        return there

    def end_the_rest():
        until = time.time() + grace
        while time.time() < until:
            if not send(0):
                return
            time.sleep(0.1)
        send(signal.SIGKILL)
    if not grace:
        send(signal.SIGKILL)
        return
    send(signal.SIGTERM)
    threading.Thread(target=end_the_rest, daemon=True).start()


class ChildProcess:
    """One CLI run: ARGV in CWD with ENV, its stdout and stderr together,
    line by line, kept whole in LOG_PATH. `drain()` from the UI thread."""

    def __init__(self, argv, cwd, env=None, log_path=None):
        self.argv = list(argv)
        self.cwd = cwd
        self.env = env
        self.log_path = log_path
        self.proc = None
        self.returncode = None
        self.stopped = False
        self._queue = queue.Queue()
        self._done = False

    def start(self):
        kw = {}
        if os.name == 'nt':
            kw['creationflags'] = subprocess.CREATE_NEW_PROCESS_GROUP
        else:
            kw['start_new_session'] = True
        self.proc = subprocess.Popen(
            self.argv, cwd=self.cwd, env=self.env, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, encoding='utf-8',
            errors='replace', bufsize=1, **kw)
        threading.Thread(target=self._read, daemon=True).start()
        return self

    def _read(self):
        log = None
        try:
            if self.log_path:
                log = open(self.log_path, 'w', encoding='utf-8')
        except OSError:
            log = None
        try:
            for line in self.proc.stdout:
                if log:
                    log.write(line)
                    log.flush()
                self._queue.put(line.rstrip('\n'))
        finally:
            if log:
                log.close()
            self.proc.wait()
            self._queue.put(None)

    def drain(self):
        """([new output lines], whether the child has ended and its output
        is all read)."""
        out = []
        while True:
            try:
                line = self._queue.get_nowait()
            except queue.Empty:
                break
            if line is None:
                self._done = True
                self.returncode = self.proc.returncode
                break
            out.append(line)
        return out, self._done

    def running(self):
        return self.proc is not None and not self._done

    def stop(self):
        """End the child and all it started (stop_tree)."""
        if self.proc is None or self._done:
            return
        self.stopped = True
        stop_tree(self.proc)

    def kill(self):
        stop_tree(self.proc, grace=0)
