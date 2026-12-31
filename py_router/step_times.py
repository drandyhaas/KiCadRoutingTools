"""step_times.py -- WHAT EACH LINE A STEP PRINTS COST: its lines in a file beside its log, each behind what went by since the line before it.

    seconds      cpu     idle  memory
      95.41    95.30     0.11   812 MB |   Cut-piece repair: GND's piece at U27.19 not joined: ...

- seconds: by the clock. A line is printed when its work is done, so this is the time of what stands on it, not of what follows;
- cpu: the processor time of the whole process, all its threads together: more than the seconds where several worked at once;
- idle: the seconds less the cpu, 0 where that is less: it waited for the disk, for another process (KiCad filling the pours) or for its turn on a busy
  machine; threads at work at the same time hide such a wait;
- memory: what the process holds now, ? where nobody says (Windows without psutil).

After QUIET seconds with no line, one says where the step is: `... still in join < repair_cut_pieces < _ask_open_nets`. A run that is stopped in the
middle so shows what it was at. (Inside one search of the compiled router nothing else runs: there the line comes when the search ends.)

`sort -rn` on the file puts the dearest lines first. autoroute has every step write one, stepNN_TAG.times by its log; a step run by hand does with
_KRT_STEP_TIMES=FILE before the command. What is printed before a step begins (its command, its knobs) and its errors stand in the log alone. The log itself is
as it was, nothing here is read by the router, and where the times cannot be written the step goes on without them."""
import os
import sys
import threading
import time

ENV = '_KRT_STEP_TIMES'
QUIET = 30.0        # seconds
DEEP = 6            # the functions a quiet line names, the innermost first


def _megabytes():
    from freed_memory import holds
    from memory_debug import get_process_memory_mb
    held = holds()
    mb = held / 2**20 if held is not None else get_process_memory_mb()
    return f'{mb:.0f}' if mb else '?'


class _Timed:
    """sys.stdout, with each line that is whole written to `out` as well behind what it cost"""

    def __init__(self, inner, out):
        self._inner, self._out, self._pid, self._part = inner, out, os.getpid(), ''
        self._lock, self._main = threading.RLock(), threading.get_ident()
        self._last = time.perf_counter(), time.process_time()
        out.write('    seconds      cpu     idle  memory\n')

    def write(self, text):
        n = self._inner.write(text)
        if os.getpid() == self._pid:            # (a copy of the process, os.fork, has clocks of its own)
            with self._lock:
                *lines, self._part = (self._part + text).split('\n')
                for line in lines if self._out else ():
                    self._say(line)
        return n

    def _say(self, line):
        try:
            now = time.perf_counter(), time.process_time()
            wall, cpu = (a - b for a, b in zip(now, self._last))
            self._last = now
            self._out.write(f'{wall:11.2f} {cpu:8.2f} {max(0.0, wall - cpu):8.2f} {_megabytes():>6} MB | {line}\n')
        except Exception:                       # (a full disk, say, stops no step: no more times)
            self._out = None

    def _watch(self):
        try:
            while self._out:
                time.sleep(QUIET / 10)
                with self._lock:
                    if self._out and time.perf_counter() - self._last[0] >= QUIET:
                        self._say('... still in ' + ' < '.join(self._at()))
        except Exception:
            self._out = None

    def _at(self):
        frame, names = sys._current_frames().get(self._main), []
        while frame and len(names) < DEEP:
            names.append(frame.f_code.co_name)
            frame = frame.f_back
        return names

    def __getattr__(self, name):
        return getattr(self._inner, name)


def start():
    """From here on, where _KRT_STEP_TIMES names a file. That file is this process's alone: those it starts are not told of it"""
    path = os.environ.pop(ENV, None)
    if not path:
        return
    try:
        timed = _Timed(sys.stdout, open(path, 'w', encoding='utf-8', errors='replace', buffering=1))
        threading.Thread(target=timed._watch, name='step_times', daemon=True).start()
    except Exception:
        return
    sys.stdout = timed
