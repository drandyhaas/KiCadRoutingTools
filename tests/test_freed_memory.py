#!/usr/bin/env python3
"""What a process has freed and still holds, and what the machine has left (py_router/freed_memory.py).

  python3 tests/test_freed_memory.py

1. tables made and freed one after the other, each larger than the last: with trim() before each the process never holds more than a sixteenth (64 MB at least) beyond the largest of
   them; what is still in use is untouched. On macOS, where the allocator keeps the last 64 such blocks: elsewhere trim does nothing, and says nothing;
2. tables of one size, over and over: nothing is given back, so none is asked for anew, where they are small, or in use at one of the last times asked; and
   what a stage before had in use is no measure for the next: its tables freed, theirs go back too;
3. a copy of a process counts from what the copy holds, not from what the process did;
4. how many processes of a size at once: all where the machine has room or does not say, fewer where it has not, one at the least;
5. what is asked of the system is a number that can be true;
6. low(): the same tables with nobody asking, given back from beside the work, by one thread for blocks within one another, which ends with the last of
   them; a copy of the process has one of its own. An engine's run is such a block (progress_stages.a_run), and a command line's whole life is
   (redo_record.record_invocation);
7. once a process of the run has come to hold LARGE, those started from there on have SPARING of macOS's allocator, but where somebody has set it: of thousands of small tables, one in fifty
   of which is still in use, such a process holds less than half of what one without it does. Where none has, nobody has it, for it costs a tenth of the time and more; and a process that has
   ended tells it as well as this one.
"""
import os
import sys
import threading
import time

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


def growing(trim, many=60):
    """the most held beyond the start, MB, over sixty (MANY) tables of 20 to 50 MB, one at a time"""
    start, most = FM.holds(), 0
    for i in range(many):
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
    check('1. tables each of another size, trimmed: no more than 64 MB beyond the largest', most < 50 + 64 + 30, most)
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
    for k in range(60):
        x = np.ones(200 * MB, np.uint8)
        if k % 3 == 0:
            FM.trim()
        del x
        if k % 3 == 1:
            FM.trim()
        if k == 6:
            given[0] = 0
    check('2. ...and none of large ones, in use now and then as it is asked', given[0] == 0, given)
    big, now = np.ones(400 * MB, np.uint8), FM.holds()
    FM.trim()
    del big
    for _ in range(5):
        FM.trim()
    check('2. what a stage held before is no measure: its 400 MB go back', FM.holds() < now - 300 * MB, (now // MB, FM.holds() // MB))
    big = np.ones(400 * MB, np.uint8)
    FM.trim()
    given[0] = 0
    r, w = os.pipe()
    pid = os.fork()
    if not pid:
        FM.trim()                               # (from here on it counts)
        now = FM.holds()
        x = np.ones(200 * MB, np.uint8)
        del x
        FM.trim()
        os.write(w, bytes([FM.holds() < now + 60 * MB]))
        os._exit(0)
    os.waitpid(pid, 0)
    n = os.read(r, 1)[0]
    check('3. a copy counts from its own: 200 MB freed there are given back, though the process itself held 400', n == 1, n)
    FM.give_back = real
    del big, kept

    # ---- 7
    import subprocess
    few = """import sys; sys.path.insert(0, sys.argv[1]); import numpy as np, freed_memory as FM
now = FM.holds(); its = [np.ones(300 + k * 7919 % 3700) for k in range(20000)]; its = its[::50]; print(FM.holds() - now)"""
    held = {}
    for word, env in (('without', {}), ('with', {FM.SPARING: '1'})):
        r = subprocess.run([sys.executable, '-c', few, os.path.join(ROOT, 'py_router')], capture_output=True, text=True,
                           env={**{k: v for k, v in os.environ.items() if k != FM.SPARING}, **env})
        held[word] = int(r.stdout) / MB
    check('7. small tables freed all over: less than half as much held with it', held['with'] < held['without'] / 2, held)
    os.environ.pop(FM.SPARING, None)
    import resource
    FM.give_back()
    ended = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss      # (the most one of this test's own processes held)
    large, FM.LARGE = FM.LARGE, max(FM.holds(), ended) + 200 * MB
    with FM.low():
        time.sleep(0.6)
        check('7. a run that holds little leaves its processes as they are', FM.SPARING not in os.environ)
        x = np.ones(FM.LARGE - FM.holds() + 100 * MB, np.uint8)
        time.sleep(0.6)
        check('7. ...and once it holds much those started from there on have it', os.environ.get(FM.SPARING) == '1')
    del x
    os.environ[FM.SPARING] = '0'
    FM.LARGE = 0
    FM.spare()
    check("7. ...but where it is set already", os.environ[FM.SPARING] == '0')
    del os.environ[FM.SPARING]
    FM.LARGE = max(FM.holds(), resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss) + 200 * MB
    FM.spare()
    was = FM.SPARING in os.environ
    subprocess.run([sys.executable, '-c', f'x = bytearray({FM.LARGE + 100 * MB})\nfor i in range(0, len(x), 4096): x[i] = 1'])
    FM.spare()
    check('7. ...and so they have once one that it started did, and has ended', not was and os.environ.pop(FM.SPARING, None) == '1')
    FM.LARGE = large
    time.sleep(0.3)                             # (their thread has ended)

    # ---- 6
    def asking():
        return sum(t.name == 'freed_memory' for t in threading.enumerate())

    def in_a_copy(ask):
        """what `ask` says in a copy of this process: a number"""
        r, w = os.pipe()
        if not os.fork():
            os.write(w, bytes([ask()]))
            os._exit(0)
        os.wait()
        return os.read(r, 1)[0]

    def until_asked():
        n = asked[0]
        while asked[0] == n:
            time.sleep(0.005)
    FM.give_back()
    many, asked, real = [asking()], [0], FM.trim
    FM.trim = lambda: (real(), asked.__setitem__(0, asked[0] + 1))
    with FM.low():
        with FM.low():
            many.append(asking())
            most = growing(until_asked, 30)
        many += [asking(), in_a_copy(asking)]
    FM.trim = real
    time.sleep(0.3)
    many += [asking(), in_a_copy(asking)]
    check('6. nobody asks in the loop, and little of what it freed is held all the same', most < 35 + 64 + 30, most)
    check('6. ...by one thread, which a copy has too, and which ends with the last block', many == [0, 1, 1, 1, 0, 0], many)
    from progress_stages import a_run
    check('6. an engine\'s run is such a block', (a_run(lambda: asking())(), time.sleep(0.3), asking()) == (1, None, 0))
    import redo_record
    os.environ.pop('REDO_MANIFEST', None)
    check('6. a command line, once it has said its first word, to its end', in_a_copy(lambda: (redo_record.record_invocation(), asking())[1]) == 1)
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

# ---- 8. what a copy has to itself: neither what it only reads, nor counted as this process's (KICAD_MEMORY_GB)
if hasattr(os, 'fork'):
    stood = np.ones(50 << 20)                                               # (400 MB)
    r_, w_ = os.pipe()
    copy_ = os.fork()
    if not copy_:
        stood.sum()                                                         # (all of it read,
        stood[:10 << 20] = 2.0                                              # 80 MB of it written to,
        new = np.ones(5 << 20)                                              # 40 MB of its own)
        os.write(w_, b'.')
        time.sleep(60)
        os._exit(0)
    os.read(r_, 1)
    has, os.environ['KICAD_MEMORY_GB'] = FM.own(copy_) / 2**20, '2'
    alone, both = FM.left(), FM.left([copy_])
    del os.environ['KICAD_MEMORY_GB']
    os.kill(copy_, 9)
    os.waitpid(copy_, 0)
    check('8. a copy has to itself what it wrote to and what it made, not what it reads', 115 < has < 150, has)
    check('8. ...and that much less is left of what the run may hold', 115 < (alone - both) / 2**20 < 150, (alone, both))
    check('8. of a process that is none: nothing', FM.own(2**22 + 1) == 0)

print(f'\n{NCHK[0] - len(BAD)}/{NCHK[0]} checks passed')
sys.exit(1 if BAD else 0)
