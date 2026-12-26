#!/usr/bin/env python3
"""What a process has freed and still holds, and what the machine has left (py_router/freed_memory.py).

  python3 tests/test_freed_memory.py

1. tables made and freed one after the other, each larger than the last: with trim() before each the process never holds more than a quarter (128 MB at least) beyond the largest of
   them; what is still in use is untouched. On macOS, where the allocator keeps the last 64 such blocks: elsewhere trim does nothing, and says nothing;
2. tables of one size, over and over: nothing is given back, so none is asked for anew;
3. a copy of a process counts from what the copy holds, not from what the process did;
4. how many processes of a size at once: all where the machine has room or does not say, fewer where it has not, one at the least;
5. what is asked of the system is a number that can be true.
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
import freed_memory as FM  # noqa: E402

BAD, NCHK, MB = [], [0], 1 << 20


def check(what, ok, got=None):
    NCHK[0] += 1
    print(('ok   ' if ok else 'FAIL ') + what + ('' if ok else f' -- got {got}'), flush=True)
    if not ok:
        BAD.append(what)


def growing(trim):
    """the most held beyond the start, MB, over sixty tables of 20 to 50 MB, one at a time"""
    start, most = FM.holds(), 0
    for i in range(60):
        trim()
        x = np.ones((20 + i // 2) * MB, np.uint8)
        most = max(most, FM.holds() - start)
        del x
    return most / MB


# ---- 5
now, free = FM.holds(), FM.left()
if sys.platform in ('darwin', 'linux'):
    check('5. what this process holds, and what the machine has left', 4 * MB < now < 4096 * MB and 16 * MB < free < 1 << 45, (now, free))
else:
    check('5. not known here: None', now is None and free is None, (now, free))

# ---- 1, 2, 3
if sys.platform == 'darwin':
    kept = np.arange(4 * MB, dtype=np.int64)
    most = growing(FM.trim)
    check('1. tables each of another size, trimmed: no more than 128 MB beyond the largest', most < 50 + 128 + 30, most)
    check('1. ...and what is in use stands as it was', bool((kept == np.arange(4 * MB, dtype=np.int64)).all()))
    FM.give_back()
    print(f'     (untrimmed, for comparison: {growing(lambda: None):.0f} MB held of tables freed)')
    FM.give_back()
    given, real = [0], FM.give_back
    FM.give_back = lambda: (given.__setitem__(0, given[0] + 1), real())
    FM.trim()
    given[0] = 0
    for _ in range(200):
        FM.trim()
        x = np.ones(30 * MB, np.uint8)
        del x
    check('2. tables of one size: none given back', given[0] == 0, given)
    big = np.ones(400 * MB, np.uint8)
    FM.trim()
    given[0] = 0
    r, w = os.pipe()
    pid = os.fork()
    if not pid:
        FM.trim()                               # (from here on it counts)
        x = np.ones(200 * MB, np.uint8)
        del x
        FM.trim()
        os.write(w, bytes([given[0]]))
        os._exit(0)
    os.waitpid(pid, 0)
    n = os.read(r, 1)[0]
    check('3. a copy counts from its own: 200 MB freed there are given back, though the process itself held 400', n == 1, n)
    FM.give_back = real
    del big, kept
else:
    FM.trim()
    FM.give_back()
    check('1. not on macOS: nothing to do', True)

# ---- 4
real = FM.left
FM.left = lambda: 10 << 30
got = [FM.side_by_side(4, each << 30) for each in (1, 2, 3, 4, 6, 20)]
FM.left = lambda: None
got.append(FM.side_by_side(4, 100 << 30))
FM.left = real
check('4. as many at once as there is room for, one at the least; all where it is not known', got == [4, 4, 3, 2, 1, 1, 4], got)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
