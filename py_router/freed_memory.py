"""freed_memory.py -- WHAT A PROCESS HAS FREED AND STILL HOLDS.

macOS's allocator keeps the last 64 freed blocks of more than 2 MB as they lie, for a next one of about their size. That is quick where the same
tables are made over and over, and it is a trap where each is of another size: none is ever taken again, and the process goes on holding the 64 it
freed last, whole. Eighty tables of 100 to 200 MB made and freed ONE AFTER THE OTHER left a process holding 10 GB with nothing in use; the bus step's
search for a group's ends held 2.7 GB with 0.6 in use, four of them at once, and the plan of all nets together 4.5 with 2.6. The allocator's own call
for this (malloc_zone_pressure_relief) gives nothing back; without that store altogether (MallocLargeCache=0) every large table's pages are asked of the
system anew, 2 to 5 % more time.

So: `trim()` before each piece of a long work gives back what was freed, where the process has come to hold a good deal more than the last time left
it with; `give_back()` does it now. Neither changes a number. Elsewhere than on macOS both do nothing (no such store was looked for there).

Python and numpy alone; nothing of the router."""
import ctypes
import os
import sys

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


def trim(_last=[None, 0]):
    """give_back, where the process has come to hold a quarter more (128 MB at least) than the last time left it with: asked before each piece of a long work
    (half a microsecond), so that of what it freed no more than that stands. Where the pieces take less, over and over, nothing is given back and nothing
    asked for anew"""
    now = holds() if sys.platform == 'darwin' else None
    if now is None:
        return
    if _last[0] != os.getpid():         # (a copy of a process begins with next to nothing of its own)
        _last[:] = os.getpid(), now
    if now > _last[1] + max(1 << 27, _last[1] // 4):
        give_back()
        _last[1] = holds()
