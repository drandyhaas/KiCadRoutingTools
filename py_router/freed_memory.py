"""freed_memory.py -- WHAT A PROCESS HAS FREED AND STILL HOLDS, and what the machine has left.

macOS's allocator keeps the last 64 freed blocks of more than 2 MB as they lie, for a next one of about their size. That is quick where the same
tables are made over and over, and it is a trap where each is of another size: none is ever taken again, and the process goes on holding the 64 it
freed last, whole. Eighty tables of 100 to 200 MB made and freed ONE AFTER THE OTHER left a process holding 10 GB with nothing in use; the bus step's
search for a group's ends held 2.7 GB with 0.6 in use, four of them at once, and the plan of all nets together 4.5 with 2.6. The allocator's own call
for this (malloc_zone_pressure_relief) gives nothing back; without that store altogether (MallocLargeCache=0) every large table's pages are asked of the
system anew, 2 to 5 % more time.

So: `give_back()` gives it back, and `trim()` does where a good deal of what the process holds has not been in use for a while. A thread asks for that four
times a second while a run lasts: `low()`, a block (every engine's: progress_stages.a_run), and `stay_low()`, from there to the process's end (every command
line's: redo_record). Asked by the loops themselves it was forgotten in some: a step that laid what was planned went from 1.4 to 3.7 GB in eight seconds,
2.5 of them freed. None of it changes a number. Elsewhere than on macOS it does nothing (no such store was looked for there).

And ONCE A PROCESS OF THE RUN HAS COME TO HOLD MUCH (LARGE), those started from there on are told to keep less of what they free (SPARING): the allocator holds on to the pages of small blocks
as well, which nobody can ask back of it, and reads when a process begins whether it may. A routing step came to 460 MB for 630 at the most so, KiCad's check of a large board to 1.5 GB for
2.0, the copies that search for a group's ends to half. It has its price: every table of more than some tens of kilobytes is asked of the system anew, and five boards took 2 to 16 % longer,
the larger the more. Nine boards in ten never come to hold so much (spare).

`left()` and `side_by_side()`: how much memory the machine can still give, and how many processes of a size it has room for at once.

Python and numpy alone; nothing of the router."""
import collections
import contextlib
import ctypes
import os
import sys
import threading
import types

import numpy as np


def give_back():
    """What was freed goes back to the system: asked for 64 blocks more, which nobody writes to, and given them back, the allocator lets the old ones go. A few
    milliseconds, and the next large tables are asked of the system anew"""
    if sys.platform == 'darwin':
        [np.empty(5 << 19, np.uint8) for _ in range(64)]


def holds(_asked=[]):
    """the bytes of memory this process holds: on macOS its footprint, on Linux its resident set; None where neither can be asked"""
    if sys.platform != 'darwin':
        try:
            with open('/proc/self/statm') as f:
                return int(f.read().split()[1]) * os.sysconf('SC_PAGE_SIZE')
        except (OSError, ValueError, AttributeError):
            return None
    if not _asked:
        _asked.extend((ctypes.CDLL('/usr/lib/libproc.dylib'), (ctypes.c_uint64 * 16)()))
    lib, got = _asked
    return got[9] if lib.proc_pid_rusage(os.getpid(), 0, ctypes.byref(got)) == 0 else None


class _Region(ctypes.Structure):        # (of <sys/proc_info.h>, proc_regioninfo: the pages of it that are the process's alone)
    _fields_ = [('_before', ctypes.c_uint32 * 4), ('_offset', ctypes.c_uint64), ('_more', ctypes.c_uint32 * 10), ('private', ctypes.c_uint32), ('_rest', ctypes.c_uint32 * 3),
                ('address', ctypes.c_uint64), ('size', ctypes.c_uint64)]


def own(pid):
    """the bytes of memory that `pid`, a copy of this process (os.fork), has to itself: what it made since, and what it wrote to of what stood -- the rest of what it reads is this process's,
    and in the count of either. 0 where that cannot be asked"""
    if sys.platform != 'darwin':
        try:
            with open(f'/proc/{pid}/smaps_rollup') as f:
                return sum(int(ln.split()[1]) << 10 for ln in f if ln.startswith('Private_'))
        except (OSError, ValueError, IndexError):
            return 0
    lib, r, at, pages = ctypes.CDLL('/usr/lib/libproc.dylib'), _Region(), 0, 0
    while lib.proc_pidinfo(pid, 7, ctypes.c_uint64(at), ctypes.byref(r), ctypes.sizeof(r)) > 0:        # (7: PROC_PIDREGIONINFO)
        pages, at = pages + r.private, r.address + r.size
    return pages * os.sysconf('SC_PAGE_SIZE')


class _Stats(ctypes.Structure):
    _fields_ = [('blocks', ctypes.c_uint), ('in_use', ctypes.c_size_t), ('most', ctypes.c_size_t), ('allocated', ctypes.c_size_t)]


def in_use(_asked=[]):
    """the bytes of what the process holds that its allocator has handed out and not got back (macOS alone: malloc_zone_statistics)"""
    if not _asked:
        lib = ctypes.CDLL(None)
        lib.malloc_zone_statistics.argtypes = [ctypes.c_void_p, ctypes.POINTER(_Stats)]
        lib.malloc_zone_statistics.restype = None
        _asked.append(lib)
    got = _Stats()
    _asked[0].malloc_zone_statistics(None, ctypes.byref(got))
    return got.in_use


def trim(_now=types.SimpleNamespace(pid=None, used=collections.deque(maxlen=4), besides=0)):
    """give_back, where the process holds a sixteenth (64 MB at least) more than it had in use at any of the last four times this was asked (a thread asks four
    times a second), beside what is not the allocator's to give (`besides`: the compiled router's maps, Python's small objects: what stood after the last
    giving back). So a loop that makes the same tables again and again keeps their memory, and what a stage leaves behind goes a second later"""
    held = holds() if sys.platform == 'darwin' else None
    if held is None:
        return
    used = in_use()
    if _now.pid != os.getpid():         # (a copy of a process begins with next to nothing of its own)
        _now.pid, _now.besides = os.getpid(), held - used
        _now.used.clear()
    _now.used.append(used)
    _now.besides = min(_now.besides, held - used)
    if held - _now.besides - max(_now.used) > max(1 << 26, used // 16):
        give_back()
        _now.besides = holds() - in_use()


#: the setting of macOS's allocator (MallocSpaceEfficient) that the processes of a run are started with once one of them has come to hold LARGE (spare), where nobody has set it
SPARING, LARGE = 'MallocSpaceEfficient', 800 << 20
_LOW = [threading.Lock(), 0, None]      # (the lock of the two; how many runs last now; the event that ends the asking)


def _ask():
    over = _LOW[2] = threading.Event()

    def asking():
        while not over.wait(0.25):
            trim()
            spare()
    threading.Thread(target=asking, name='freed_memory', daemon=True).start()


def _in_a_copy():
    """(a copy of the process, os.fork, has the runs and not the thread)"""
    _LOW[0] = threading.Lock()
    if _LOW[1]:
        _ask()


def spare():
    """SPARING for the processes started from here on, once this one holds LARGE, or one that it started, or that one, did and has ended -- and at once where KICAD_MEMORY_GB says that
    memory is short: what works side by side then is as many as have room"""
    if sys.platform == 'darwin' and SPARING not in os.environ:
        import resource
        if os.environ.get('KICAD_MEMORY_GB') or max(holds() or 0, resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss) > LARGE:
            os.environ[SPARING] = '1'


def stay_low():
    """trim, and spare, asked four times a second beside whatever the process does, from here to its end"""
    if sys.platform == 'darwin':
        with _LOW[0]:
            _LOW[1] += 1
            if _LOW[1] == 1:
                spare()
                _ask()


@contextlib.contextmanager
def low():
    """...while the block runs. A block in another, or beside one: they share the thread"""
    stay_low()
    try:
        yield
    finally:
        if sys.platform == 'darwin':
            with _LOW[0]:
                _LOW[1] -= 1
                if not _LOW[1]:
                    _LOW[2].set()


if sys.platform == 'darwin':
    os.register_at_fork(after_in_child=_in_a_copy)


def left(copies=()):
    """the bytes of memory this process and the copies it makes of itself may still take: what the machine can give (_machine), and no more than KICAD_MEMORY_GB leaves beside what the process
    holds, and its `copies` [pid] that run (own), where that is set -- for several boards at once on one machine, each a run that would else take all that is free. What runs side by side
    then runs one after the other, to the same end. None where nobody says"""
    free, most = _machine(), os.environ.get('KICAD_MEMORY_GB')
    if most:
        mine = max(0, int(float(most) * 2**30) - (holds() or 0) - sum(map(own, copies)))
        free = mine if free is None else min(free, mine)
    return free


def _machine():
    """the bytes of memory this machine can still give, as its system reckons it (macOS: all that is neither wired nor packed away already, what others hold idle with it; Linux: MemAvailable);
    None where it does not say"""
    try:
        if sys.platform == 'darwin':
            lib, got = ctypes.CDLL(None), []
            for name in (b'hw.memsize', b'kern.memorystatus_level'):        # (the second in per cent of the first)
                v, n = ctypes.c_uint64(), ctypes.c_size_t(8)
                if lib.sysctlbyname(name, ctypes.byref(v), ctypes.byref(n), None, ctypes.c_size_t(0)):
                    return None
                got.append(v.value)
            return got[0] * got[1] // 100
        with open('/proc/meminfo') as f:
            return next(int(ln.split()[1]) << 10 for ln in f if ln.startswith('MemAvailable:'))
    except (OSError, AttributeError, StopIteration, ValueError):
        return None


def side_by_side(many, each):
    """how many of `many` that come to hold `each` bytes the machine has memory for at once: all, where it has or does not say; one at the least"""
    free = left()
    return many if free is None else max(1, min(many, int(free // max(1, each))))
