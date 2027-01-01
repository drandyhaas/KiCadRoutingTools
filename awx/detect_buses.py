"""The taut string of each net of a bus: the shortest way round the obstacles it can be pulled to, the bus's other nets
left out (taut_fast.relax_many), each worked out once (taut_paths and its memo)."""
from __future__ import annotations

from typing import Callable, Dict, List, Sequence, Tuple

import atexit
from array import array
import json
import os
import awx_settings
import topo_strings as ts

Pt = Tuple[float, float]

# THE TAUT MEMO, sharded. A taut path is a pure function of its two ends
# and the obstacle model it relaxes against, so it is memoised on
# `ends@signature` and persists across processes (the fanout loop and the
# braid are separate runs on the same ends and copper). One file held
# every entry ever computed: 158 MB, 31,000 entries, loaded in full by
# every process (1.6 s, two processes per K) and REWRITTEN in full each
# time a run added an entry -- a cold K41 dumped it twenty times. Now a
# file per THREE-hex-digit prefix of the signature under tmp/taut_memo/,
# loaded on first touch, only dirty shards written, merged with what is
# on disk first (a parallel chain's additions survive), entries untouched
# beyond TAUT_MAX_ENTRIES per shard dropped oldest-first at write time.
# The old single file is migrated into shards once and renamed; a
# two-digit shard of the layout before (256 files, a stage's 48 lookups
# parsed 43 of them, 167 MB, 2 s) is split into its three-digit shards
# the first time one of them is touched, and renamed.
# ON DISK ONLY WHEN ASKED (TAUT_MEMO=1): it serves a harness that plans the same bench again and again (a fanout loop,
# a population search, a whole-route loop), and it would otherwise grow without bound beside the code on the machine
# of anyone routing their own board. Off, the memo lives in the process: a string is still relaxed once per run.
_TAUT_DISK = awx_settings.get('TAUT_MEMO', '0') not in ('', '0')


def memo_on_disk():
    """True when the taut strings are kept on disk (TAUT_MEMO=1: a harness), False when they live in the process"""
    return _TAUT_DISK
_TAUT_MEMO_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              'tmp', 'taut_memo')
_TAUT_MEMO_LEGACY = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 'tmp', 'taut_memo.json')
# WORK-BOUNDED, NOT CLOCK-BOUNDED (2026-09-12). This was
# `TAUT_MAX_AGE = 14 * 86400`: whether a cached string survived a write was
# decided by the CALENDAR. The memo is a pure cache so it could not change
# an answer, but a wall clock deciding what the next process sees is
# exactly what the repo's no-timeouts rule forbids, and it made "what is
# in the memo" depend on when you last ran. A shard is now capped by ENTRY
# COUNT, oldest-inserted first, which is deterministic given the same
# sequence of runs.
TAUT_MAX_ENTRIES = 20000
_TAUT_SHARDS: Dict[str, dict] = {}
_TAUT_DIRTY = set()
_TAUT_MIGRATED = False
_TAUT_LOADED_BYTES = 0
_TAUT_LOOKUPS = [0, 0]      # asked, answered


def memo_stats():
    """(shards resident in this process, their bytes on disk, lookups,
    hits)."""
    return len(_TAUT_SHARDS), _TAUT_LOADED_BYTES, _TAUT_LOOKUPS[0], _TAUT_LOOKUPS[1]


def _memo_report():
    n, b, asked, hit = memo_stats()
    if n and _TAUT_DISK:
        print(f'taut memo: {n} shard(s) resident, {b / 1048576:.0f} MB on disk, '
              f'{asked} lookups, {hit} hits', flush=True)


atexit.register(_memo_report)


SHARD_DIGITS = 3


def _shard_of(key):
    return key.rsplit('@', 1)[-1][:SHARD_DIGITS] or '0' * SHARD_DIGITS


def _shard_path(prefix):
    return os.path.join(_TAUT_MEMO_DIR, prefix + '.json')


def _compact(d):
    """A shard as parsed from JSON -> its resident form: per key
    (array('d') of the points flattened, t or None for a legacy entry
    without a stamp). A nested list of two-element lists cost 3.6x the
    shard's size on disk (measured: 4.9 MB of shards -> 17 MB resident);
    the flat double array is 16 bytes a point, under the JSON text."""
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            pts, t = v['p'], v.get('t')
        else:
            pts, t = v, None
        out[k] = (array('d', (c for pt in pts for c in pt)), t)
    return out


def _expand(d, now):
    """The resident form back to JSON's, a legacy entry stamped `now`."""
    return {k: {'p': [[a[i], a[i + 1]] for i in range(0, len(a), 2)],
                't': now if t is None else t}
            for k, (a, t) in d.items()}


def _load_shard(prefix):
    try:
        with open(_shard_path(prefix), encoding='utf-8') as f:
            return _compact(json.load(f))
    except (OSError, ValueError):
        return {}


def _read_shard(prefix):
    if len(prefix) == SHARD_DIGITS and not os.path.exists(_shard_path(prefix)):
        _split_shard(prefix[:SHARD_DIGITS - 1])
    return _load_shard(prefix)


def _split_shard(old):
    """A shard of the shorter layout into this one's, once: each entry to
    the shard its key now names (after the entries already there, which are
    newer), the old file renamed. Two processes splitting it at once write
    the same entries."""
    if not os.path.exists(_shard_path(old)):
        return
    import time as _t
    now = _t.time()
    by = {}
    for k, v in _load_shard(old).items():
        by.setdefault(_shard_of(k), {})[k] = v
    try:
        for prefix, d in sorted(by.items()):
            d.update(_load_shard(prefix))
            _write_shard(prefix, d, now)
        os.replace(_shard_path(old), _shard_path(old) + '.split')
    except OSError:
        pass


def _memo_migrate():
    """The single-file memo into shards, once: every entry it holds is
    still a valid answer, and a board that has been run pays nothing."""
    global _TAUT_MIGRATED
    if _TAUT_MIGRATED or not _TAUT_DISK:
        return
    _TAUT_MIGRATED = True
    if not os.path.exists(_TAUT_MEMO_LEGACY):
        return
    import time as _t
    try:
        with open(_TAUT_MEMO_LEGACY, encoding='utf-8') as f:
            old = json.load(f)
    except (OSError, ValueError):
        return
    os.makedirs(_TAUT_MEMO_DIR, exist_ok=True)
    now = _t.time()
    by = {}
    for k, v in old.items():
        by.setdefault(_shard_of(k), {})[k] = (array('d', (c for pt in v for c in pt)), now)
    for prefix, d in by.items():
        cur = _read_shard(prefix)
        cur.update(d)
        _write_shard(prefix, cur, now)
    os.replace(_TAUT_MEMO_LEGACY, _TAUT_MEMO_LEGACY + '.migrated')
    print(f'taut memo: {len(old)} entries migrated into {len(by)} shards '
          f'under {os.path.relpath(_TAUT_MEMO_DIR)}', flush=True)


def _write_shard(prefix, d, now):
    tmp = _shard_path(prefix) + f'.{os.getpid()}.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(_expand(d, now), f)
    os.replace(tmp, _shard_path(prefix))


import atexit as _atexit
_atexit.register(lambda: _memo_save(force=True))   # the last dirty shards


def _memo_shard(prefix):
    d = _TAUT_SHARDS.get(prefix)
    if d is None and not _TAUT_DISK:
        d = _TAUT_SHARDS[prefix] = {}
    if d is None:
        _memo_migrate()
        d = _TAUT_SHARDS[prefix] = _read_shard(prefix)
        global _TAUT_LOADED_BYTES
        try:
            _TAUT_LOADED_BYTES += os.path.getsize(_shard_path(prefix))
        except OSError:
            pass
    return d


def _memo_get(key):
    e = _memo_shard(_shard_of(key)).get(key)
    _TAUT_LOOKUPS[0] += 1
    if e is None:
        return None
    _TAUT_LOOKUPS[1] += 1
    a = e[0]
    return list(zip(a[0::2], a[1::2]))


def _memo_put(key, pts):
    import time as _t
    prefix = _shard_of(key)
    _memo_shard(prefix)[key] = (array('d', (c for pt in pts for c in pt)), _t.time())
    _TAUT_DIRTY.add(prefix)
    _TAUT_SINCE_SAVE[0] += 1


# ...and the WRITE trigger is a count of new entries, not a 60-second
# clock. Same reason: the old rule made which entries reached disk for the
# NEXT process a function of wall time. 111 writes of a K41 search cost
# 24 s, so the point of the throttle was to batch them -- a count batches
# them just as well and reproducibly.
_TAUT_SAVE_EVERY_N = int(awx_settings.get('TAUT_SAVE_EVERY_N', '400'))
_TAUT_SINCE_SAVE = [0]


def _memo_save(force=False):
    """Dirty shards only, merged with the shard on disk (another process
    may have added to it meanwhile), stale entries dropped. Throttled to
    one write a minute (the memo is a cache: a crash loses new strings,
    nothing else); `force` writes now, and atexit forces the last one."""
    import time as _t
    if not _TAUT_DISK:
        _TAUT_DIRTY.clear()
        return
    if not _TAUT_DIRTY:
        return
    if not force and _TAUT_SINCE_SAVE[0] < _TAUT_SAVE_EVERY_N:
        return
    _TAUT_SINCE_SAVE[0] = 0
    now = _t.time()          # still STAMPED, for a human reading a shard
    try:
        os.makedirs(_TAUT_MEMO_DIR, exist_ok=True)
        for prefix in sorted(_TAUT_DIRTY):
            disk = _read_shard(prefix)
            mine = _TAUT_SHARDS.get(prefix, {})
            for k, v in mine.items():
                if v[1] is not None:
                    disk[k] = v
                elif k not in disk:
                    disk[k] = (v[0], now)
            keep = disk
            if len(disk) > TAUT_MAX_ENTRIES:      # oldest INSERTED first
                keep = dict(list(disk.items())[-TAUT_MAX_ENTRIES:])
            _write_shard(prefix, keep, now)
            _TAUT_SHARDS[prefix] = keep
    except OSError:
        pass
    _TAUT_DIRTY.clear()


def taut_paths(nets: Sequence[str],
               ends: Dict[str, Tuple[Pt, Pt, str]],
               obs_for: Callable[[str], 'ts.Obstacles'],
               log=None) -> Dict[str, List[Pt]]:
    """One taut string per net, tooth -> ball, avoiding static copper."""
    import taut_clean as tc
    import taut_fast as tf
    out = {}
    dirty = False
    # The batched, convergent relaxation (taut_fast): every string missing
    # from the memo relaxed together in one array, contact as a constraint
    # (no wedged oscillation), a string that touches nothing leaves after
    # one block. Its memo entries carry their own tag.
    # (#fast2: a string no taut path -- diverged, or past three chords -- is its chord, taut_fast; the memo's strings
    # from before it were the folded ones)
    tag = '#fast2'
    todo = []
    for nm in nets:
        obs = obs_for(nm)
        key = (f'{ends[nm][0][0]:.4f},{ends[nm][0][1]:.4f}>'
               f'{ends[nm][1][0]:.4f},{ends[nm][1][1]:.4f}@{obs.signature()}{tag}')
        hit = _memo_get(key)
        if hit is not None:
            out[nm] = hit
        else:
            todo.append((nm, key, obs))
    if todo:
        res = tf.relax_many([(ends[nm][0], ends[nm][1], obs) for (nm, _k, obs) in todo])
        for (nm, key, obs), (pts, it) in zip(todo, res):
            pts, it, status, n_re = tc.assess(pts, it, obs)
            _memo_put(key, pts)
            dirty = True
            out[nm] = pts
            if status == 'violating':
                print(f'TAUT VIOLATING: {nm} -- {tc.last} (assert-only)', flush=True)
            elif status == 'tolerated':
                print(f'TAUT tolerated: {nm} -- {tc.last}', flush=True)
    if dirty:
        _memo_save()
    return out
