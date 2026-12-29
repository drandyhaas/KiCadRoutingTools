"""
Net obstacle caching for PCB routing.

Provides pre-computation and incremental updates for per-net obstacles,
dramatically speeding up routing by avoiding redundant obstacle calculations.
"""
from __future__ import annotations

from typing import List, Tuple, Dict, Set, Optional
from dataclasses import dataclass, field
import copy
import functools
import math
from collections import OrderedDict
from operator import attrgetter
import numpy as np

from kicad_parser import PCBData, pad_is_bare_hole
from routing_config import GridRouteConfig, GridCoord, extra_on_layer
import routing_defaults as defaults
from routing_utils import build_layer_map, iter_pad_blocked_cells, \
    pad_blocked_cells_array, segment_blocked_cells_array, segment_blocked_spans, \
    GRID_TIE_EPS, ALL_STEPS, step_reach
from net_queries import expand_pad_layers


# Import Rust router
import sys
import env_knobs
import os
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'rust_router')))
import rust_alloc  # noqa: E402,F401  # issue #419: set MIMALLOC_PURGE_DELAY before grid_router loads

try:
    from grid_router import GridObstacleMap
except ImportError:
    GridObstacleMap = None


_PACK_OFFSET = 1 << 20  # grid coords stay well within +/-2^20 at any allowed grid step

# --- Obstacle-map ref-count ledger (issue #309) --------------------------------
# KICAD_OBSTACLE_LEDGER=1 arms a cheap per-object ledger over the persistent
# working map: every NetObstacleData gets a creation serial, and every
# add/remove of a cache object against the WORKING map (identified by id(); set
# by build_working_obstacle_map) is recorded with its call site. The invariant
# `working == base + sum(current caches)` holds iff, at end of run, every
# serial's adds - removes == 1 for objects still resident in the cache dict and
# == 0 for replaced/dropped ones. obstacle_ledger_report() prints the serials
# (and sites) that violate it - naming the exact leaking interleaving that the
# whole-map KICAD_OBSTACLE_AUDIT diff can only total. Raw (non-cache) list ops
# on the working map are accounted separately by get_stats() deltas per site.
import itertools as _it
from geometry_utils import via_span_layer_indices
_UID = _it.count(1)
_LEDGER_ENV = os.environ.get("KICAD_OBSTACLE_LEDGER") == "1"
_LEDGER = None
if _LEDGER_ENV:
    import itertools as _itertools
    _LEDGER = {
        "wid": None,             # id() of the persistent working map
        "serial": _itertools.count(1),
        "meta": {},              # serial -> (net_id, creation site)
        "adds": {},              # serial -> {site: count}
        "removes": {},           # serial -> {site: count}
        "raw": {},               # site -> [d_cells, d_vias] cumulative (raw list ops)
        "events": 0,
    }


# ---------------------------------------------------------------------------
# CELL WATCH (#803). The ledger above accounts per cache-OBJECT and per call
# SITE; neither can answer "who unblocked THIS cell". That is the question a
# contact DRC violation asks: a track ended on a foreign via's centre, so that
# cell must have been free when the track routed, and something freed it.
#
#   KICAD_CELL_WATCH="77.80,91.20;75.70,90.50"   (board mm, ';'-separated)
#   KICAD_CELL_WATCH_GRID=0.1                    (grid step; must match the run)
#
# Every cache add/remove and every raw list op re-queries the watched cells and
# prints only TRANSITIONS, with the call site -- so the output is the blocked/
# free history of exactly those cells, not a flood.
_CELL_WATCH = None
_CELL_WATCH_STATE = {}


def _cell_watch_spec():
    global _CELL_WATCH
    if _CELL_WATCH is not None:
        return _CELL_WATCH
    spec = os.environ.get("KICAD_CELL_WATCH", "").strip()
    if not spec:
        _CELL_WATCH = []
        return _CELL_WATCH
    step = float(os.environ.get("KICAD_CELL_WATCH_GRID", "0.1"))
    out = []
    for part in spec.split(";"):
        part = part.strip()
        if not part:
            continue
        try:
            xs, ys = part.split(",")
            x, y = float(xs), float(ys)
        except ValueError:
            print(f"[CELLWATCH] bad spec {part!r} -- want 'x,y' in mm")
            continue
        out.append((int(round(x / step)), int(round(y / step)), x, y))
    print(f"[CELLWATCH] watching {len(out)} cell(s) at grid {step}: "
          + ", ".join(f"({x},{y})->g({gx},{gy})" for gx, gy, x, y in out))
    _CELL_WATCH = out
    return _CELL_WATCH


def ledger_cell_watch(obstacles, site: str) -> None:
    """Print blocked/free TRANSITIONS of the watched cells, with the site."""
    cells = _cell_watch_spec()
    if not cells:
        return
    try:
        n = obstacles.num_layers
        n = n() if callable(n) else n
    except Exception:
        n = 4
    # VIA-block state first: it is layer-independent, has NO source/target
    # override, and it -- not is_blocked -- is what gates via PLACEMENT. A cell
    # can be correctly cell-blocked while its via-block is missing, which is
    # exactly how a via lands on a foreign track.
    for gx, gy, mx, my in cells:
        try:
            vb = bool(obstacles.is_via_blocked(gx, gy))
        except Exception:
            vb = None
        if vb is not None:
            key = (id(obstacles), gx, gy, 'via')
            prev = _CELL_WATCH_STATE.get(key)
            if prev is None:
                _CELL_WATCH_STATE[key] = vb
            elif prev != vb:
                _CELL_WATCH_STATE[key] = vb
                print(f"[CELLWATCH] ({mx},{my}) VIA-BLOCK: "
                      f"{'BLOCKED' if prev else 'free'} -> "
                      f"{'BLOCKED' if vb else 'FREE'}   @ {site}")
    for gx, gy, mx, my in cells:
        for li in range(int(n)):
            try:
                b = bool(obstacles.is_blocked(gx, gy, li))
            except Exception:
                continue
            key = (id(obstacles), gx, gy, li)
            prev = _CELL_WATCH_STATE.get(key)
            if prev is None:
                _CELL_WATCH_STATE[key] = b
                continue
            if prev != b:
                _CELL_WATCH_STATE[key] = b
                print(f"[CELLWATCH] ({mx},{my}) layer{li}: "
                      f"{'BLOCKED' if prev else 'free'} -> "
                      f"{'BLOCKED' if b else 'FREE'}   @ {site}")


def _ledger_site(depth: int = 2, frames: int = 3) -> str:
    import sys as _sys
    parts = []
    try:
        f = _sys._getframe(depth)
    except ValueError:
        return "?"
    for _ in range(frames):
        if f is None:
            break
        parts.append(f"{os.path.basename(f.f_code.co_filename)}:{f.f_code.co_name}:{f.f_lineno}")
        f = f.f_back
    return " <- ".join(parts)


def ledger_set_working_map(obstacles) -> None:
    """Mark `obstacles` as THE persistent working map the ledger audits.

    Also resets the per-run books: a process can host MORE THAN ONE routing
    run (route.py's end-of-run reconciliation re-invokes batch_route on the
    written output, #348), and each run has its own working map and cache
    objects. Without the reset, the second run's ledger report grades the
    FIRST run's records against the second run's final cache and prints
    phantom UNBALANCED serials."""
    if _LEDGER is not None:
        _LEDGER["wid"] = id(obstacles)
        # KEEP meta across the reset. Serials are unique for the life of the
        # process, so an old entry can never collide with a new one -- and this
        # run's caches are precomputed BEFORE its working map is built
        # (route.py:1928 then :1952), so wiping meta here erased the net-id of
        # every initially-built cache. The report then printed "net ?" for
        # exactly the objects most likely to be unbalanced, which is the whole
        # question it exists to answer.
        _LEDGER["adds"] = {}
        _LEDGER["removes"] = {}
        _LEDGER["raw"] = {}
        _LEDGER["events"] = 0
        _LEDGER["scaffold"] = [0, 0]   # SCAFFOLD WATCH: [calls checked, leaks]


def _ledger_cache_op(op: str, obstacles, cache_data) -> None:
    if _LEDGER is None or _LEDGER["wid"] != id(obstacles):
        return
    serial = getattr(cache_data, "_audit_serial", 0)
    site = _ledger_site(depth=3)
    book = _LEDGER["adds" if op == "add" else "removes"]
    per = book.setdefault(serial, {})
    per[site] = per.get(site, 0) + 1
    _LEDGER["events"] += 1


def ledger_raw_delta(obstacles, site_tag: str, d_cells: int, d_vias: int) -> None:
    """Record a raw (non-cache) mutation of the working map, as get_stats deltas."""
    if _LEDGER is None or _LEDGER["wid"] != id(obstacles):
        return
    ent = _LEDGER["raw"].setdefault(site_tag, [0, 0])
    ent[0] += d_cells
    ent[1] += d_vias
    _LEDGER["events"] += 1


# ---------------------------------------------------------------------------
# SCAFFOLD WATCH. The books above cannot see a route leaving its own search
# state on a map: they follow the WORKING map alone (`wid`), while Phase 3
# routes every multipoint net on a per-net clone, and they count only the
# ref-counted cells. Free vias and allowed cells are plain sets that no cache
# object carries, and the end-of-run audit samples the working map after
# restore_obstacles_inplace has emptied both. Measured on a ch32v003_usb route
# step before route_multipoint_taps took its stamps off: every one of its 20
# calls left free vias, allowed rects or source/target overrides on the map it
# was handed (and the stub-switch retry, while it was still handed the first
# pass's map, started on them), and the audit, the ledger and the content check
# all printed BALANCED / OK.
#
# So, with the ledger armed, route_multipoint_taps checks its own contract
# (nothing it stamps survives the call) on whatever map it was handed: a copy
# of the map on entry is compared with the map on return around every
# terminal and via of the net, where the stamps go, and the ref-counted totals
# and the override count with get_stats(). Allowed cells are only visible
# inside a BGA zone, so both sides are probed under one zone laid over those
# cells (on copies).


def ledger_scaffold_begin(obstacles):
    """Entry snapshot for ledger_scaffold_end, or None when the ledger is off."""
    if _LEDGER is None:
        return None
    try:
        return obstacles.clone(), obstacles.get_stats()
    except Exception:                                          # noqa: BLE001
        return None


def _scaffold_probe_cells(pcb_data, net_id, config, result, reach=5):
    """Cells within `reach` of every terminal of the net (its pads and the
    multipoint pad_info cells, which can be stub ends rather than pads) and
    every via it has or routed: where a terminal escape rect (radius 5) or a
    free via can land. A free via anywhere else still moves get_stats()[6]."""
    step = config.grid_step
    centres = {(int(round(p.global_x / step)), int(round(p.global_y / step)))
               for p in pcb_data.pads_by_net.get(net_id, [])}
    centres |= {(int(p[0]), int(p[1]))
                for p in (result or {}).get('multipoint_pad_info') or ()}
    vias = [v for v in pcb_data.vias if v.net_id == net_id]
    vias += list((result or {}).get('new_vias') or ())
    centres |= {(int(round(v.x / step)), int(round(v.y / step))) for v in vias}
    return sorted({(gx + dx, gy + dy) for gx, gy in centres
                   for dx in range(-reach - 1, reach + 2)
                   for dy in range(-reach - 1, reach + 2)})


def ledger_scaffold_end(token, obstacles, pcb_data, net_id, config, result,
                        what: str = "route_multipoint_taps") -> None:
    """Compare `obstacles` on return with the entry snapshot; print one
    SCAFFOLD LEAK line when the call left anything behind (see SCAFFOLD WATCH)."""
    if token is None or _LEDGER is None:
        return
    try:
        before, st0 = token
        st1 = obstacles.get_stats()
        cells = _scaffold_probe_cells(pcb_data, net_id, config, result)
        nl = obstacles.num_layers
        fv = sum(1 for gx, gy in cells
                 if obstacles.is_free_via(gx, gy) != before.is_free_via(gx, gy))
        za, zb = obstacles.clone(), before.clone()
        if cells:
            xs, ys = [c[0] for c in cells], [c[1] for c in cells]
            for z in (za, zb):
                z.clear_source_target_cells()
                z.set_bga_zone(min(xs), min(ys), max(xs), max(ys))
        opened = 0
        for gx, gy in cells:
            if zb.is_via_blocked(gx, gy) and not za.is_via_blocked(gx, gy):
                opened += 1
            elif any(zb.is_blocked(gx, gy, li) and not za.is_blocked(gx, gy, li)
                     for li in range(nl)):
                opened += 1
        d = {"blocked_cells": st1[0] - st0[0], "blocked_vias": st1[1] - st0[1],
             "blocked_vias_rungs": st1[7] - st0[7], "free_vias": st1[6] - st0[6]}
        leak = fv or opened or st1[5] or any(d.values())
        book = _LEDGER.setdefault("scaffold", [0, 0])
        book[0] += 1
        if leak:
            book[1] += 1
            name = getattr((getattr(pcb_data, 'nets', None) or {}).get(net_id),
                           'name', None) or str(net_id)
            print(f"[OBSTACLE LEDGER] SCAFFOLD LEAK {what} {name}: "
                  f"{fv} free-via cell(s) changed, {opened} cell(s) opened "
                  f"(allowed/unblocked), {st1[5]} source/target override(s) "
                  f"left, totals " + " ".join(f"{k} {v:+d}" for k, v in d.items())
                  + f"  @ {_ledger_site(depth=3, frames=2)}")
    except Exception as e:                                     # noqa: BLE001
        print(f"[OBSTACLE LEDGER] scaffold check skipped ({e})")


def run_obstacle_audit(base_obstacles, working_obstacles,
                       net_obstacles_cache: Dict[int, "NetObstacleData"],
                       label: str = "", pcb_data=None, config=None) -> None:
    """End-of-run ref-count integrity audit (issue #309), shared by every
    front-end that maintains a persistent working map + per-net cache dict.

    Invariant: working == base + sum(current net caches). Clones the working
    map, removes every net's CURRENT cache, and compares entry counts to the
    base. Any residual in the ref-counted sets is a leak (an add not mirrored
    by a remove) or an over-decrement. Fully defensive; env-gated by callers.

    With `pcb_data` and `config` it also runs the CONTENT audit (#806,
    invariant E): the ref-count invariants above say nothing about whether
    the cells in the map are the RIGHT cells -- a cache entry computed before
    a net was routed, never refreshed, and removed/re-added in balance passes
    A/B/C while the routed copper is invisible to every search on the map.
    See `run_obstacle_content_audit`.
    """
    try:
        if base_obstacles is None or working_obstacles is None:
            return
        probe = working_obstacles.clone_fresh()
        cache = net_obstacles_cache or {}
        for _nid, _cd in list(cache.items()):
            remove_net_obstacles_from_cache(probe, _cd)
        labels = ("blocked_cells", "blocked_vias", "stub_prox",
                  "layer_prox", "cross_layer", "source_target", "free_vias",
                  "blocked_vias_small")  # #568: 8th get_stats element
        # HARD = ref-counted obstacle sets that cause DRC/routing errors when
        # leaked; SOFT = proximity/cost maps whose residual is expected.
        # blocked_vias_small is HARD with a sharper failure mode than a leak:
        # an unbalanced small map makes rung-1 vias LEGAL where they aren't.
        hard = {"blocked_cells", "blocked_vias", "source_target", "free_vias",
                "blocked_vias_small"}
        bs, ps = base_obstacles.get_stats(), probe.get_stats()
        resid = [(labels[i], ps[i] - bs[i])
                 for i in range(min(len(labels), len(bs), len(ps)))]
        leak = [(n, d) for n, d in resid if d != 0 and n in hard]
        soft = [(n, d) for n, d in resid if d != 0 and n not in hard]
        print("\n" + "=" * 60)
        print(f"[OBSTACLE AUDIT{' ' + label if label else ''}] "
              f"working - sum(caches) vs base ({len(cache)} net caches removed)")
        if leak:
            print("  LEAK/DESYNC in ref-counted obstacle maps:")
            for n, d in leak:
                print(f"    {n}: {d:+d} cells unaccounted for by any net cache")
        else:
            print("  BALANCED: ref-counted maps (blocked_cells/blocked_vias/"
                  "source_target/free_vias) return exactly to base.")
        if soft:
            print("  (soft cost maps, residual expected: "
                  + ", ".join(f"{n} {d:+d}" for n, d in soft) + ")")
        print("=" * 60)
        if _LEDGER_ENV:
            obstacle_ledger_report(net_obstacles_cache)
    except Exception as e:
        print(f"[OBSTACLE AUDIT] skipped ({e})")
    if pcb_data is not None and config is not None:
        run_obstacle_content_audit(working_obstacles, net_obstacles_cache,
                                   pcb_data, config, label=label)


def _cache_cells_and_vias(cd: "NetObstacleData"):
    """A cache entry's (N,3) blocked cells and (M,2) blocked via cells, with
    the #815 spans expanded -- the cell multiset the map actually holds."""
    cells = [np.asarray(cd.blocked_cells, dtype=np.int64).reshape(-1, 3)]
    spans = getattr(cd, 'blocked_cell_spans', None)
    if spans is not None and len(spans):
        s = np.asarray(spans, dtype=np.int64).reshape(-1, 4)
        n = (s[:, 2] - s[:, 1] + 1)
        gx = np.repeat(s[:, 0], n)
        li = np.repeat(s[:, 3], n)
        gy = np.concatenate([np.arange(lo, hi + 1) for lo, hi in zip(s[:, 1], s[:, 2])]) \
            if len(s) else np.empty(0, dtype=np.int64)
        cells.append(np.stack([gx, gy, li], axis=1))
    vias = [np.asarray(cd.blocked_vias, dtype=np.int64).reshape(-1, 2)]
    vspans = getattr(cd, 'blocked_via_spans', None)
    if vspans is not None and len(vspans):
        vias.append(np.asarray(expand_via_spans(np.asarray(vspans, dtype=np.int32)),
                               dtype=np.int64).reshape(-1, 2))
    return np.concatenate(cells), np.concatenate(vias)


def run_obstacle_content_audit(working_obstacles, net_obstacles_cache,
                               pcb_data, config, label: str = "") -> Optional[Dict]:
    """Invariant E (#806): the working map BLOCKS every cell the board's
    CURRENT copper says it should, for every net the cache tracks.

    Recomputes each cached net's footprint from `pcb_data` exactly as
    rip_up_net / restore_net do, and queries the working map cell by cell.
    A cell the fresh footprint holds that the map does not block is an
    UNDER-BLOCK: copper a later search on this map (a ripped victim's
    reroute, a terminal restore, the mincut probe) will route straight
    through. Distinct from A/B/C, which only check that adds and removes
    balance -- a stale-but-balanced entry passes them.

    MEASURED ON A `clone_fresh()` COPY, NOT THE LIVE MAP. `is_blocked()` folds
    in the SOURCE/TARGET exemption: a cell whose refcount is positive answers
    False while it sits in `source_target_cells`, so a route may start and end
    on its own pads. Those overrides are cleared at the START of the next route
    (`routing_context.prepare_obstacles_inplace`), not the end of the current
    one, so after a pass's last route they linger -- and this audit then read
    them as UNDER-BLOCKS. `clone_fresh()` preserves every block and clears
    exactly that set, so the query measures what the map HOLDS.

    Measured on kicad_files/flat_hierarchy (2026-09-16), with the map otherwise
    correct: 42 and 814 "NOT blocked" cells, of which 42 and 814 -- every one --
    were endpoint exemptions and 0 were map errors. Without this the metric
    cannot distinguish a real under-block from a route that simply ended on a
    pad, which is the one thing it exists to tell you.

    Returns the counts (also printed), or None when nothing could be checked.
    """
    try:
        if working_obstacles is None or not net_obstacles_cache:
            return None
        # Fall back to the live map if the clone is unavailable (a probe/mock
        # without clone_fresh): a noisier answer beats no audit at all, so say
        # which one was used rather than silently degrading.
        _exempt_free = working_obstacles
        _on_clone = False
        try:
            _exempt_free = working_obstacles.clone_fresh()
            _on_clone = True
        except Exception:                      # noqa: BLE001
            pass
        n_nets = n_cells = n_missing = n_vias = n_vmissing = 0
        n_rvias = n_rmissing = 0
        n_entry_stale = 0
        stale_nets = []
        stale_entries = []
        for nid in sorted(net_obstacles_cache):
            fresh = precompute_net_obstacles(pcb_data, nid, config)
            cells, vias = _cache_cells_and_vias(fresh)
            if len(cells):
                cells = _unique_rows(cells.astype(np.int32))
            if len(vias):
                vias = _unique_rows(vias.astype(np.int32))
            n_nets += 1
            # Bookkeeping staleness, independent of what ELSE covers a cell:
            # cells the board's copper says this net owns that its cache
            # entry (= what the map was told) does not carry.
            ent_cells, _ent_vias = _cache_cells_and_vias(net_obstacles_cache[nid])
            ent_keys = set(map(tuple, ent_cells.tolist()))
            entry_missing = sum(1 for c in cells.tolist() if tuple(c) not in ent_keys)
            miss = 0
            for gx, gy, li in cells:
                if not _exempt_free.is_blocked(int(gx), int(gy), int(li)):
                    miss += 1
            vmiss = 0
            for gx, gy in vias:
                if not _exempt_free.is_via_blocked(int(gx), int(gy)):
                    vmiss += 1
            # #1226: every via rung too. A search at rung r >= 1 reads that
            # rung alone, so copper missing there is an under-block the
            # rung-0 query above cannot see (it is how raw adds stamped only
            # into rung 0 went unnoticed).
            rmiss = 0
            for _r, _rc in sorted((getattr(fresh, 'blocked_vias_rungs', None) or {}).items()):
                if _rc is None or not len(_rc):
                    continue
                _rc = _unique_rows(np.asarray(_rc, dtype=np.int32).reshape(-1, 2))
                n_rvias += len(_rc)
                for gx, gy in _rc:
                    if not _exempt_free.is_via_blocked_rung(int(gx), int(gy), int(_r)):
                        rmiss += 1
            n_rmissing += rmiss
            n_cells += len(cells)
            n_vias += len(vias)
            n_missing += miss
            n_vmissing += vmiss
            n_entry_stale += entry_missing
            name = getattr(pcb_data.nets.get(nid), 'name', None) or str(nid)
            if entry_missing:
                stale_entries.append((name, entry_missing, len(cells)))
            if miss or vmiss or rmiss:
                stale_nets.append((name, miss, len(cells), vmiss, len(vias), rmiss))
        print("\n" + "=" * 60)
        print(f"[OBSTACLE CONTENT{' ' + label if label else ''}"
              f"{'' if _on_clone else ' (LIVE MAP -- source/target exemptions counted)'}] "
              f"{n_nets} nets recomputed from pcb_data: {n_cells} cells checked, "
              f"{n_missing} NOT blocked in working map; {n_vias} via cells checked, "
              f"{n_vmissing} NOT via-blocked; {n_entry_stale} cells absent from "
              f"their net's cache entry ({len(stale_entries)} stale entries); "
              f"{n_rvias} rung via cells checked, {n_rmissing} NOT blocked at "
              f"their rung")
        for name, em, c in stale_entries[:12]:
            print(f"    stale entry {name}: {em}/{c} current cells not in its entry")
        if len(stale_entries) > 12:
            print(f"    ... and {len(stale_entries) - 12} more stale entries")
        if stale_nets:
            print(f"  UNDER-BLOCK: {len(stale_nets)} net(s) whose current copper "
                  f"the working map does not block:")
            for name, m, c, vm, vc, rm in stale_nets[:12]:
                print(f"    {name}: {m}/{c} cells, {vm}/{vc} via cells missing"
                      + (f", {rm} rung via cells missing" if rm else ""))
            if len(stale_nets) > 12:
                print(f"    ... and {len(stale_nets) - 12} more")
        else:
            print("  CONTENT OK: every cached net's current copper is blocked "
                  "in the working map.")
        print("=" * 60)
        return {'nets': n_nets, 'cells': n_cells, 'missing': n_missing,
                'vias': n_vias, 'via_missing': n_vmissing,
                'rung_vias': n_rvias, 'rung_via_missing': n_rmissing,
                'entry_stale': n_entry_stale, 'stale_entries': stale_entries,
                'stale_nets': stale_nets}
    except Exception as e:
        print(f"[OBSTACLE CONTENT] skipped ({e})")
        return None


def obstacle_ledger_report(final_cache: Dict[int, "NetObstacleData"]) -> None:
    """Print every cache object whose working-map adds/removes don't balance."""
    if _LEDGER is None:
        print("[OBSTACLE LEDGER] not armed (KICAD_OBSTACLE_LEDGER != 1)")
        return
    resident = {getattr(cd, "_audit_serial", 0) for cd in (final_cache or {}).values()}
    serials = set(_LEDGER["adds"]) | set(_LEDGER["removes"])
    bad = []
    for s in sorted(serials):
        adds = _LEDGER["adds"].get(s, {})
        removes = _LEDGER["removes"].get(s, {})
        balance = sum(adds.values()) - sum(removes.values())
        expected = 1 if s in resident else 0
        if balance != expected:
            bad.append((s, balance, expected, adds, removes))
    print("\n" + "=" * 60)
    print(f"[OBSTACLE LEDGER] {_LEDGER['events']} events, "
          f"{len(serials)} cache objects touched the working map, "
          f"{len(resident)} resident at end")
    if _LEDGER["events"] == 0:
        print("  WARNING: zero events recorded - instrument did not engage "
              "(working map id never matched?)")
    for s, balance, expected, adds, removes in bad:
        net_id, created = _LEDGER["meta"].get(s, ("?", "?"))
        print(f"  UNBALANCED serial {s} (net {net_id}): adds-removes={balance}, "
              f"expected {expected} (resident={s in resident})")
        print(f"    created at: {created}")
        for site, n in adds.items():
            print(f"    +{n} add    {site}")
        for site, n in removes.items():
            print(f"    -{n} remove {site}")
    if not bad:
        print("  cache-object ledger BALANCED (leak, if any, is in raw ops below)")
    _sc = _LEDGER.get("scaffold") or [0, 0]
    print(f"  scaffold watch (route_multipoint_taps, any map): {_sc[0]} call(s) "
          f"checked, {_sc[1]} left per-route state behind")
    raw = {k: v for k, v in _LEDGER["raw"].items() if v[0] or v[1]}
    if raw:
        print("  raw-op cumulative stats deltas (should cancel per add/remove pair):")
        for site, (dc, dv) in sorted(raw.items()):
            print(f"    cells {dc:+d} vias {dv:+d}  {site}")
    print("=" * 60)

# Bitmap dedupe allocates one bool per cell in the rows' bounding box; cap the
# allocation (200M bools = 200MB) and fall back to sorting for outliers.
_BITMAP_DEDUPE_MAX_CELLS = 200_000_000


def expand_via_spans(spans: "np.ndarray") -> "np.ndarray":
    """(K,3) [gx, lo, hi] spans -> (N,2) [gx, gy] cells.

    Only for the few consumers that genuinely need cells (the #568 small-via
    array, diagnostics). The routing path never calls this: expanding in Python
    costs 7.4 us against a 0.17 us memo hit, which is why the stamping APIs
    expand in Rust instead.
    """
    if spans is None or len(spans) == 0:
        return np.empty((0, 2), dtype=np.int32)
    lo = spans[:, 1].astype(np.int64)
    counts = (spans[:, 2].astype(np.int64) - lo + 1)
    counts[counts < 0] = 0
    total = int(counts.sum())
    if total == 0:
        return np.empty((0, 2), dtype=np.int32)
    out = np.empty((total, 2), dtype=np.int32)
    out[:, 0] = np.repeat(spans[:, 0], counts)
    starts = np.zeros(len(counts), dtype=np.int64)
    np.cumsum(counts[:-1], out=starts[1:])
    out[:, 1] = (np.repeat(lo, counts)
                 + (np.arange(total, dtype=np.int64) - np.repeat(starts, counts)))
    return out


#: Rows marked at a time, and rows a net's cells may come to before those there are marked (_Rows): both bound the memory, no cell hangs on either
_ROWS_AT_A_TIME = 1 << 22
_ROWS_BEFORE_MARKING = 1 << 24


class _Rows(list):
    """The arrays of cells a net blocks, as its copper's stamps come to them: put together to one each time they are many, for a
    supply's pads lie side by side and block the same cells -- 90 million rows on one board where 17 million cells were left of them
    (the pair step's peak 8.9 GB as they were put together at the end, 6.1 so)."""

    def __init__(self):
        super().__init__()
        self.rows, self.most = 0, _ROWS_BEFORE_MARKING

    def append(self, arr):
        super().append(arr)
        self.rows += len(arr)
        if self.rows > self.most:
            self[:] = [_unique_rows(*self)]
            self.rows = len(self[0])
            self.most = max(_ROWS_BEFORE_MARKING, 2 * self.rows)


def _unique_rows(*arrs: np.ndarray) -> np.ndarray:
    """Row-deduplicate an int32 (N,2) or (N,3) cell array, or several together.

    Equivalent to np.unique(arr, axis=0) except for row order, which callers
    must not rely on (these are unordered cell sets). np.unique(axis=0) sorts
    rows as void records, which dominated routing time at fine grid steps;
    marking cells in a bounding-box bitmap dedupes without sorting at all.
    Several arrays, and a long one piece by piece, are marked one after the
    other: put together first they stood in memory four times over.
    """
    arrs = [a for a in arrs if len(a)] or arrs[:1]
    mins = np.min([a.min(axis=0) for a in arrs], axis=0)
    dims = (np.max([a.max(axis=0) for a in arrs], axis=0) - mins + 1).astype(np.int64)
    total = int(np.prod(dims))
    if total > _BITMAP_DEDUPE_MAX_CELLS:
        arr = np.concatenate(arrs)
        # Sparse outlier (huge extent): pack rows into scalar int64 keys so
        # np.unique sorts scalars instead of void records.
        a = arr.astype(np.int64)
        key = ((a[:, 0] + _PACK_OFFSET) << 21) | (a[:, 1] + _PACK_OFFSET)
        if a.shape[1] == 3:
            key = (key << 8) | a[:, 2]
        _, idx = np.unique(key, return_index=True)
        return arr[idx]
    seen = np.zeros(total, dtype=bool)
    for arr in arrs:
        for k in range(0, len(arr), _ROWS_AT_A_TIME):
            seen[np.ravel_multi_index((arr[k:k + _ROWS_AT_A_TIME] - mins).T, dims)] = True
    uniq = np.flatnonzero(seen)
    out = np.empty((len(uniq), arrs[0].shape[1]), dtype=arrs[0].dtype)
    for i, col in enumerate(np.unravel_index(uniq, dims)):
        out[:, i] = col + mins[i]
    return out


@dataclass
class NetObstacleData:
    """Cached obstacle data for a single net.

    Pre-computed blocked cells and vias for fast batch adding.
    Uses numpy arrays for memory efficiency (12 bytes per cell vs 72+ for tuples).
    """
    # Blocked cells as numpy array of shape (N, 3) with columns [gx, gy, layer_idx]
    # dtype=int32 for efficient storage
    blocked_cells: np.ndarray = field(default_factory=lambda: np.empty((0, 3), dtype=np.int32))
    # Blocked via positions as numpy array of shape (M, 2) with columns [gx, gy]
    blocked_vias: np.ndarray = field(default_factory=lambda: np.empty((0, 2), dtype=np.int32))
    # #568: via-block cells at the SMALL fab-rung reserve (KICAD_VIA_RUNG=2
    # only; empty otherwise). Stamped/removed in lockstep with blocked_vias --
    # once the map's small set is non-empty, rung-1 queries trust it
    # EXCLUSIVELY for dynamic copper, so an unbalanced stamp doesn't just leak
    # cells, it makes small vias legal where they aren't (audit-enforced).
    blocked_vias_small: np.ndarray = field(default_factory=lambda: np.empty((0, 2), dtype=np.int32))
    # #530 decision 4: via-block cells at every OTHER via geometry a routed net
    # uses ({rung: (M, 2)}; rung r >= 1 per obstacle_cache.via_rungs). Stamped
    # and removed in lockstep with blocked_vias, like blocked_vias_small (which
    # is the env-armed #568 small rung and stays a separate channel).
    blocked_vias_rungs: dict = field(default_factory=dict)
    # #815: SEGMENT keep-outs, as capsule SPANS instead of cells --
    # (K, 4) [gx, gy_lo, gy_hi, layer] and (K, 3) [gx, gy_lo, gy_hi].
    #
    # Why segments and not everything: a capsule is convex, so a column is one
    # contiguous run and a span costs 12 bytes where its ~8.3 cells cost 66 --
    # 5.2x denser. That density is the point: the capsule memo was thrashing
    # (on glasgow, 2,270,477 of 2,317,497 misses were EVICTIONS, ~54 s/route
    # re-rasterising capsules it had already computed), and the memo can only
    # hold a working set the CONSUMER is willing to take in span form.
    # Pad and via keep-outs stay cells: they come from the integer offset
    # tables (circle_offsets / pad_blocked_cells_array), not the capsule memo,
    # so spans would buy nothing there.
    #
    # These are stamped and UNSTAMPED in lockstep with the cell arrays by
    # add_/remove_net_obstacles_from_cache. Rust expands them, so the add and
    # the remove walk the identical cell multiset and the refcounts balance --
    # the invariant route.py asserts and test_obstacle_addremove_parity.py /
    # test_obstacle_map_balance.py defend. Unlike the cell arrays these are NOT
    # row-deduplicated: two overlapping same-net capsules refcount a shared
    # cell twice, which is harmless precisely because the remove is symmetric.
    blocked_cell_spans: np.ndarray = field(default_factory=lambda: np.empty((0, 4), dtype=np.int32))
    blocked_via_spans: np.ndarray = field(default_factory=lambda: np.empty((0, 3), dtype=np.int32))


# #568 run-scoped interlock. `_via_rung_unsafe` lives on pcb_data, but the
# RAW map mirrors in obstacle_map get only (obstacles, config) -- they cannot
# see it, so they used to arm the small map on the env var alone, defeating
# the interlock exactly where it matters (an unfrozen base + raw-only small
# stamps = rung-1 searches blind to base copper). Arming is a property of the
# RUN, so both sides consult this one flag.
_RUNG_UNSAFE = False


def set_rung_unsafe(flag: bool) -> None:
    """Disarm (or re-arm) #568 rung-1 legality for this run. Called by the
    engine when it builds a base the rung-1 map cannot be trusted against."""
    global _RUNG_UNSAFE
    _RUNG_UNSAFE = bool(flag)


def rung_small_armed() -> bool:
    """True when rung-1 small-via legality may be stamped/trusted this run."""
    return env_knobs.VIA_RUNG_2 and not _RUNG_UNSAFE


def _rung_api(obstacles_or_none=None) -> bool:
    """True when the loaded grid_router carries the #530 rung API (0.22.0+)."""
    try:
        import grid_router as _gr
        return hasattr(_gr.GridObstacleMap, 'add_blocked_vias_rung_batch')
    except Exception:                                          # noqa: BLE001
        return False


def via_rungs(config, pcb_data=None):
    """#530 decision 4: the via geometries the obstacle map carries a
    legality rung for, as an ordered list of (diameter, drill); rung r is
    ``via_rungs(...)[r-1]`` (rung 0 is the run's via_size/via_drill). One
    rung per DISTINCT per-net via geometry in ``config.net_via_sizes``,
    largest first; the env-armed #568 small fab rung, when it exists, keeps
    its historical slot as rung 1 ahead of them. Empty on a board where
    every net uses the run's via, and on a 0.21.x binary."""
    if not _rung_api():
        return []
    rungs = []
    small = _small_via_pair(config, pcb_data) if pcb_data is not None else None
    if small is not None:
        rungs.append((round(small[0], 4), round(small[1], 4)))
    sizes = getattr(config, 'net_via_sizes', None) or {}
    run = (round(config.via_size, 4), round(config.via_drill, 4))
    extra = sorted({(round(d, 4), round(h, 4)) for d, h in sizes.values()},
                   key=lambda p: (-p[0], -p[1]))
    for p in extra:
        if p != run and p not in rungs:
            rungs.append(p)
    return rungs


def rung_for_net(config, pcb_data, net_id: int) -> int:
    """The via-legality rung a search for ``net_id`` must use: 0 at the run's
    via, else the index of the net's own geometry in ``via_rungs``."""
    sizes = getattr(config, 'net_via_sizes', None) or {}
    v = sizes.get(net_id)
    if not v:
        return 0
    key = (round(v[0], 4), round(v[1], 4))
    for i, p in enumerate(via_rungs(config, pcb_data), 1):
        if p == key:
            return i
    return 0


def _small_via_pair(config, pcb_data):
    """#568: the fab-ladder (diameter, drill) the rung-1 legality map is
    stamped at -- the FIRST ladder entry smaller than the configured via,
    the SAME selection rule as the boxed-endpoint rung search
    (single_ended_routing._rung_search_pair; the mid-retry _via_rung_retry
    was removed 2026-08-05), so map and search agree by construction. None
    when rust mode is off
    (KICAD_VIA_RUNG != 2) or no smaller rung exists."""
    if not rung_small_armed():
        return None
    # Safety interlock: rung-1 legality is only sound when BASE copper blocks
    # every rung (the frozen static bitmap). A flow that builds an UNFROZEN
    # base and then adds small-stamped caches would leave base copper missing
    # from the small map -- under-blocking, not leaking. Such flows (the vis
    # branch) mark the board; stamping then never arms, small stays empty,
    # and rung-1 queries fall back to full-size legality (safe everywhere).
    if getattr(pcb_data, '_via_rung_unsafe', False):
        set_rung_unsafe(True)   # make the raw mirrors honor it too
        return None
    try:
        from fab_tiers import escalation_rungs
        ncu = len([l for l in (pcb_data.board_info.copper_layers or [])
                   if l.endswith('.Cu')]) or 2
        # None under --escalation off: no small-via rung exists to search at.
        for f in escalation_rungs(ncu):
            pair = (round(f['via_diameter'], 3), round(f['via_drill'], 3))
            if pair[0] < config.via_size - 1e-9:
                return pair
    except Exception:
        return None
    return None


class _NetItems:
    """One net's tracks, vias and filled copper graphics, in board order --
    exactly what `_precompute_net_obstacles` would select by scanning the
    whole board for that net."""
    __slots__ = ('segments', 'vias', 'filled')

    def __init__(self):
        self.segments, self.vias, self.filled = [], [], []


_NO_ITEMS = _NetItems()


def _index_net_items(pcb_data: PCBData) -> Dict[int, _NetItems]:
    """Every net's `_NetItems` from ONE pass over the board.

    A per-net build otherwise scans every segment and via on the board and
    rebuilds every filled graphic shape (`filled_graphic_shapes`), once per
    net and again per via rung -- on a board carrying 89k segments of
    net-tagged copper art that was ~94 ms per net, 729 nets x 2 passes, for
    a cache whose nets each own a handful of items. Grouping preserves each
    net's board order, so every per-net array is built from the same items
    in the same order as the scan would give."""
    from check_drc import filled_graphic_shapes
    index: Dict[int, _NetItems] = {}
    for seg in pcb_data.segments:
        it = index.get(seg.net_id)
        if it is None:
            it = index[seg.net_id] = _NetItems()
        it.segments.append(seg)
    for via in pcb_data.vias:
        it = index.get(via.net_id)
        if it is None:
            it = index[via.net_id] = _NetItems()
        it.vias.append(via)
    for sh in filled_graphic_shapes(pcb_data):
        it = index.get(sh.net_id)
        if it is None:
            it = index[sh.net_id] = _NetItems()
        it.filled.append(sh)
    return index


def precompute_net_obstacles(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                              extra_clearance: float = 0.0,
                              diagonal_margin: float = defaults.DIAGONAL_MARGIN,
                              _small_pass: bool = False,
                              _items: Optional[_NetItems] = None) -> NetObstacleData:
    """`_items`: this net's tracks, vias and filled graphics, already picked
    out of `pcb_data` (`_index_net_items`), so a caller building many nets'
    entries does not rescan the whole board for each. None scans."""
    _area = getattr(config, 'area_clearance', None)
    if _area is not None:
        return _compose_area_cache(_area, pcb_data, net_id, config, extra_clearance,
                                   diagonal_margin, _small_pass, _items)
    return _precompute_net_obstacles(pcb_data, net_id, config, extra_clearance,
                                     diagonal_margin, _small_pass, _items)


def _compose_area_cache(area, pcb_data, net_id, config, extra_clearance,
                        diagonal_margin, _small_pass, _items=None) -> NetObstacleData:
    """#1843: a net's keep-out on a board with a clearance rule scoped by a
    rule area -- the rows at the class values outside the areas and the rows
    at each area's value inside it, as ONE entry, so every add and remove of
    it balances."""
    from area_clearance import compose_rows
    data = _precompute_net_obstacles(pcb_data, net_id, area.outside_config(config),
                                     extra_clearance, diagonal_margin, _small_pass,
                                     _items)
    near = area.regions_near(area.net_bounds(pcb_data, net_id),
                             area.stamp_reach(config, extra_clearance))
    if not near:
        # no row of this net can reach an area: the class-value rows are
        # the composition (every row is outside, no region keeps any)
        return data
    inner = [_precompute_net_obstacles(pcb_data, net_id, area.region_config(config, i),
                                       extra_clearance, diagonal_margin, _small_pass,
                                       _items)
             if i in near else None
             for i in range(len(area.regions))]
    from types import SimpleNamespace
    inner = [d if d is not None else SimpleNamespace(blocked_vias_rungs={})
             for d in inner]
    # the #568 small rung is the SAME array as blocked_vias_small
    _alias = data.blocked_vias_rungs.get(1) is data.blocked_vias_small
    for name, kind in (('blocked_cells', 'cells'), ('blocked_vias', 'vias'),
                       ('blocked_vias_small', 'vias'),
                       ('blocked_cell_spans', 'cell_spans'),
                       ('blocked_via_spans', 'via_spans')):
        rows = compose_rows(area, config, kind, getattr(data, name, None),
                            [getattr(d, name, None) for d in inner])
        if kind in ('cells', 'vias') and len(rows):
            rows = _unique_rows(rows)
        setattr(data, name, rows)
    for r in list(data.blocked_vias_rungs):
        if r == 1 and _alias:
            data.blocked_vias_rungs[r] = data.blocked_vias_small
            continue
        rows = compose_rows(area, config, 'vias', data.blocked_vias_rungs[r],
                            [d.blocked_vias_rungs.get(r) for d in inner])
        data.blocked_vias_rungs[r] = _unique_rows(rows) if len(rows) else rows
    return data


class _CellCollector:
    """A map stand-in that collects a stamp's batches into a per-net cache's
    cell lists (#1853), so a stamp written against the map serves both."""
    __slots__ = ('cells', 'vias')

    def __init__(self, cells: list, vias: list):
        self.cells, self.vias = cells, vias

    def add_blocked_cells_batch(self, cells):
        self.cells.append(np.asarray(cells, dtype=np.int32).reshape(-1, 3))

    def add_blocked_vias_batch(self, vias):
        self.vias.append(np.asarray(vias, dtype=np.int32).reshape(-1, 2))


def _precompute_net_obstacles(pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                              extra_clearance: float = 0.0,
                              diagonal_margin: float = defaults.DIAGONAL_MARGIN,
                              _small_pass: bool = False,
                              _items: Optional[_NetItems] = None) -> NetObstacleData:
    """Pre-compute obstacle cells for a single net.

    Returns cached data that can be quickly added to obstacle maps via batch operations.

    Args:
        pcb_data: PCB data structure
        net_id: Net ID to compute obstacles for
        config: Routing configuration
        extra_clearance: Additional clearance (for diff pair routing)
        diagonal_margin: Extra margin for via blocking near diagonal segments

    Returns:
        NetObstacleData with blocked_cells and blocked_vias lists
    """
    # #1842: under a via span this reads the board as the span sees it
    # (via_span.obstacle_board), at every call -- the run's first build and
    # each rebuild after a rip or a route alike.
    if getattr(config, 'via_span', None):
        from via_span import obstacle_board as _span_board
        pcb_data = _span_board(pcb_data, config)
        _items = None      # an index of the caller's board is not this board
    if _items is not None:
        _net_segments, _net_vias, _net_filled = _items.segments, _items.vias, _items.filled
    else:
        _net_segments = [s for s in pcb_data.segments if s.net_id == net_id]
        _net_vias = [v for v in pcb_data.vias if v.net_id == net_id]
        _net_filled = None          # picked out below, only when needed
    coord = GridCoord(config.grid_step)
    num_layers = len(config.layers)
    layer_map = build_layer_map(config.layers)

    # Cross-class clearance (PR392): this per-net cache is the keep-out that OTHER
    # routed nets must respect around net_id's copper, so it is priced at net_id's
    # own KiCad pairwise clearance = max(routing-side floor, net_id's class). A
    # single value per net keeps the per-layer precompute cheap (one lookup, no
    # per-obstacle branching). Inert (== config.clearance) when no map is set, so
    # the whole function is byte-identical to pre-PR392 then.
    obs_clearance = config.obstacle_clearance(net_id)

    # Collect cell arrays; deduplicated with np.unique at the end (same
    # unique-cell semantics as the per-cell sets this replaces)
    blocked_cells_set: List["np.ndarray"] = _Rows()
    blocked_vias_set: List["np.ndarray"] = _Rows()
    # #815: segment keep-outs accumulate here in SPAN form; pads and vias stay
    # in the cell lists above (they come from integer offset tables, not the
    # capsule memo, so spans buy nothing there).
    blocked_cell_spans_set: List["np.ndarray"] = []
    blocked_via_spans_set: List["np.ndarray"] = []

    # Precompute per-layer expansion values for impedance-controlled and power net routing
    # Use to_grid_dist_safe for via-related clearances to avoid grid quantization DRC errors
    expansion_mm_by_layer = {}
    via_block_mm_by_layer = {}
    layer_widths = []  # per-layer future-routing-track width (impedance / power)
    for layer_name in config.layers:
        # Use per-net width for power nets, otherwise layer width (impedance) or default
        layer_width = config.get_net_track_width(net_id, layer_name)
        # Routing-side width for the via->track ring: the FUTURE track that must
        # clear this net's vias belongs to whatever net routes next, so its
        # half-width is the routing-side RESERVE width (#156: nominal for the
        # single-ended engine, the impedance layer width for the diff engine) --
        # never this net's own configured (power) width, which the routed net's
        # track_margin already covers. Matches obstacle_map's
        # _via_track_reach_mm_per_layer (the via stamp's reach).
        layer_widths.append(config.route_reserve_width(layer_name))
        # #498: a .kicad_dru layer rule REPLACES the net/class value on its layer.
        clr_l = config.layer_clearance(layer_name, obs_clearance, net_id)
        # A track-scoped DRU rule RAISES the seg-vs-seg capsule only (#735);
        # the via ring keeps clr_l. Add/remove parity is automatic (the same
        # NetObstacleData arrays are batch-added and batch-removed).
        trk_l = config.track_obstacle_clearance(net_id, clr_l)
        expansion_mm = (layer_width / 2 + trk_l + config.route_reserve_width(layer_name) / 2
                        + extra_on_layer(extra_clearance, layer_name))
        # Float keep-out half-width for the capsule segment stamp (no floor): the
        # true perpendicular clearance, so off-grid / diagonal tracks are covered.
        expansion_mm_by_layer[layer_name] = max(coord.grid_step, expansion_mm)
        # Segment via-block: future ROUTE via (config.via_size) near this net's copper.
        via_block_mm = (config.via_size / 2 + layer_width / 2 + clr_l + extra_clearance
                        + config.via_hole_extra(clr_l))
        via_block_mm_by_layer[layer_name] = via_block_mm

    # Process segments. Keep-out from the segment's ACTUAL width in BOTH
    # directions, not the net's configured width: a pre-existing wide/diff-pair
    # trace (e.g. a 0.2mm trunk placed by route_diff) under-reserved when
    # stamped at the default 0.127 track width (#172); and a wide-CONFIGURED
    # net's narrow pre-existing copper (a 0.1mm fanout stub on a net configured
    # 0.3 via --power-nets) over-blocked by (configured-actual)/2 per side when
    # the old max(layer_w, seg_w) let the configured width win -- sealing real
    # escape corridors past power stubs (over-blocking audit F3). The base map
    # (build_base_obstacle_map) already stamps foreign copper at seg.width;
    # this keeps the cache at parity. Normal tracks (seg.width == configured)
    # are unaffected - no blanket margin.
    for seg in _net_segments:
        layer_idx = layer_map.get(seg.layer)
        if layer_idx is None:
            # Copper on a layer OUTSIDE config.layers: tracks cannot go there,
            # but a VIA spans the whole stack and must respect it (butterstick
            # DQ11 class -- see build_base_obstacle_map). Via keep-out only.
            if seg.layer.endswith('.Cu'):
                seg_w = seg.width if (getattr(seg, 'width', 0) and seg.width > 0) \
                    else config.track_width
                via_block_mm = (config.via_size / 2 + seg_w / 2
                                + config.layer_clearance(seg.layer, obs_clearance, net_id)  # #498
                                + extra_clearance
                                + config.via_hole_extra(config.layer_clearance(seg.layer, obs_clearance, net_id)))
                _vs = segment_blocked_spans(          # #815
                    seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                    via_block_mm, coord.grid_step)
                if len(_vs):
                    blocked_via_spans_set.append(_vs)
            continue
        layer_w = config.get_net_track_width(net_id, seg.layer)
        seg_w = seg.width if (getattr(seg, 'width', 0) and seg.width > 0) else layer_w
        own_half = seg_w / 2
        # #1931: this net's copper graphic is a Graphic to a scoped rule
        _gr = getattr(seg, 'graphic', False)
        if seg_w == layer_w and not (_gr and config.scoped_clearance is not None):
            expansion_mm = expansion_mm_by_layer.get(seg.layer, coord.grid_step)
            via_block_mm = via_block_mm_by_layer.get(seg.layer)
        else:
            _clr_l = config.layer_clearance(  # #498
                seg.layer, (config.obstacle_clearance(net_id, graphic=True) if _gr
                            else obs_clearance), net_id, graphic=_gr)
            _trk_l = config.track_obstacle_clearance(net_id, _clr_l, graphic=_gr)  # dru track rule
            expansion_mm = max(coord.grid_step,
                               own_half + _trk_l
                               + config.route_reserve_width(seg.layer) / 2
                               + extra_on_layer(extra_clearance, seg.layer))
            via_block_mm = (config.via_size / 2 + own_half + _clr_l + extra_clearance
                            + config.via_hole_extra(_clr_l))
        _collect_segment_obstacles(seg, coord, layer_idx, expansion_mm,
                                   blocked_cell_spans_set, blocked_via_spans_set,
                                   via_block_mm)
    # #1181: a net-tagged FILLED graphic of this net is copper inside too; the
    # loop above stamped only its perimeter (net-0 footprint copper never gets
    # here -- the base map stamps it).
    if net_id:
        from obstacle_map import filled_graphic_interior_runs, _interior_run_rows
        if _net_filled is None:
            from check_drc import filled_graphic_shapes
            # the net's own segments hold every shape tagged with it
            _net_filled = [_sh for _sh in filled_graphic_shapes(pcb_data, _net_segments)
                           if _sh.net_id == net_id]
        for _sh in _net_filled:
            _runs = filled_graphic_interior_runs(
                pcb_data, coord, _sh,
                getattr(pcb_data.board_info, 'board_bounds', None))
            if not len(_runs):
                continue
            _li = layer_map.get(_sh.layer)
            if _li is not None:
                blocked_cell_spans_set.append(_interior_run_rows(_runs, _li))
            blocked_via_spans_set.append(_runs)

    # Process vias: the one via stamp of the search's maps (obstacle_map.via_keepout_cells) at the via's ACTUAL
    # size (via_keepout_reach): a fanout via-in-pad is larger than config.via_size (e.g. 0.45 vs 0.3). #498: the
    # via meets each layer's copper ON that layer (a per-layer rule); barrels meet on every stack layer (the stack
    # max); #1853: a hole_clearance rule holds a track off its HOLE.
    from obstacle_map import via_keepout_reach
    for via in _net_vias:
        _collect_via_obstacles(via, coord, num_layers,
                               via_keepout_reach(via, config, obs_clearance, extra_clearance, net_id=net_id),
                               diagonal_margin if extra_clearance > 0 else None,
                               blocked_cells_set, blocked_vias_set,
                               routing_layers=config.layers)
        # #441: net-INDEPENDENT drill hole-to-hole keepout, stamped into the via
        # map IN ADDITION to the copper via-via disc above (which is copper-only:
        # vs/2 + via_size/2 + clearance). A future ROUTE via must also clear this
        # via's DRILL by the fab hole-to-hole floor -- without it two different-net
        # vias drill within it (vis_nir_spec / cryologger_aws: diff-net via drills
        # ~0.26mm overlap on boards whose min_hole_to_hole > the copper spacing).
        # Mirrors precompute_via_placement_obstacles's plane-path disc exactly
        # (float-centre, strict <); added to blocked_vias_set so it is added AND
        # removed with the whole NetObstacleData -- ref-count balanced (#208).
        _h2h = getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0
        if _h2h > 0 and getattr(via, 'drill', 0) > 0:
            _gx, _gy = coord.to_grid(via.x, via.y)
            _req = via.drill / 2.0 + config.via_drill / 2.0 + _h2h
            _de = coord.to_grid_dist_safe(_req) + 1  # ceil + 1-cell bbox margin
            _off = np.arange(-_de, _de + 1)
            _dxg, _dyg = np.meshgrid(_off, _off, indexing="ij")
            _cx = (_gx + _dxg) * config.grid_step
            _cy = (_gy + _dyg) * config.grid_step
            # Boundary cells resolve OPEN (GRID_TIE_EPS), exactly as
            # block_via_cells_near_drills does -- this disc is a documented
            # MIRROR of it, and giving one side the epsilon and not the other
            # desynced the incremental via map from a fresh rebuild by 2 cells
            # (test_shared_via_maps). drill/2 + via_drill/2 + h2h lands on an
            # exact grid multiple readily: 0.15 + 0.15 + 0.5 = 0.8 = 16 x 0.05.
            _dm = ((_cx - via.x) ** 2 + (_cy - via.y) ** 2) < (_req - GRID_TIE_EPS) ** 2
            if _dm.any():
                blocked_vias_set.append(
                    np.column_stack([(_gx + _dxg)[_dm], (_gy + _dyg)[_dm]]).astype(np.int32))

    # Process pads
    pads = pcb_data.pads_by_net.get(net_id, [])
    for pad in pads:
        _collect_pad_obstacles(pad, coord, layer_map, config, extra_clearance,
                                blocked_cells_set, blocked_vias_set,
                                obs_clearance=(obs_clearance if config.scoped_clearance is None
                                               else config.pad_obstacle_clearance(pad)))
    if getattr(config, 'hole_rules', None) is not None:
        # #1853: the pads' HOLES at a hole_clearance rule, as the base map
        # holds the pads of the nets a step does not route
        from obstacle_map import stamp_hole_rule_pad_holes
        stamp_hole_rule_pad_holes(_CellCollector(blocked_cells_set, blocked_vias_set),
                                  pads, config, extra_clearance)

    # Concatenate and deduplicate (the Rust map refcounts batch adds, so
    # each cell must appear once per net - same as the old set semantics)
    if blocked_cells_set:
        blocked_cells_arr = _unique_rows(*blocked_cells_set)
    else:
        blocked_cells_arr = np.empty((0, 3), dtype=np.int32)

    if blocked_vias_set:
        blocked_vias_arr = _unique_rows(*blocked_vias_set)
    else:
        blocked_vias_arr = np.empty((0, 2), dtype=np.int32)

    # Spans are NOT row-deduplicated: overlapping same-net capsules refcount a
    # shared cell more than once, which is harmless because the unstamp walks
    # the identical array (see NetObstacleData.blocked_cell_spans).
    blocked_cell_spans_arr = (np.concatenate(blocked_cell_spans_set)
                              if blocked_cell_spans_set
                              else np.empty((0, 4), dtype=np.int32))
    blocked_via_spans_arr = (np.concatenate(blocked_via_spans_set)
                             if blocked_via_spans_set
                             else np.empty((0, 3), dtype=np.int32))

    data = NetObstacleData(
        blocked_cells=blocked_cells_arr,
        blocked_vias=blocked_vias_arr,
        blocked_cell_spans=blocked_cell_spans_arr,
        blocked_via_spans=blocked_via_spans_arr,
    )
    # #568 dual stamping: a second pass with the via size/drill swapped for the
    # small fab rung; only its blocked_vias survive (blocked_cells are
    # via-size-independent and discarded). Two-pass is the correct-first cut --
    # single-pass dual radii is the optimization if the cost shows up.
    if not _small_pass:
        # The rung passes stamp this net's copper again at another via, from
        # the same items this pass selected.
        if _items is None and not getattr(config, 'via_span', None):
            _items = _NetItems()
            _items.segments, _items.vias = _net_segments, _net_vias
            _items.filled = _net_filled if _net_filled is not None else []
        _sp = _small_via_pair(config, pcb_data)
        if _sp is not None:
            from dataclasses import replace as _dc_replace
            _sd = precompute_net_obstacles(
                pcb_data, net_id,
                _dc_replace(config, via_size=_sp[0], via_drill=_sp[1]),
                extra_clearance, diagonal_margin, _small_pass=True, _items=_items)
            # #568 small rung still stamps CELLS (add_blocked_vias_small_batch
            # has no span twin, and this path is off unless KICAD_VIA_RUNG=2),
            # so expand the segment spans back and merge with the cell part.
            _small_cells = [_sd.blocked_vias]
            if len(_sd.blocked_via_spans):
                _small_cells.append(expand_via_spans(_sd.blocked_via_spans))
            _small_cat = [a for a in _small_cells if len(a)]
            data.blocked_vias_small = (_unique_rows(*_small_cat)
                                       if _small_cat
                                       else np.empty((0, 2), dtype=np.int32))
        # #530 decision 4: one more pass per distinct per-net via geometry, so
        # a net searched at its own via sees this net's copper at the right
        # reserve. The env-armed small rung above is rung 1 when present;
        # via_rungs() orders them the same way rung_for_net numbers them.
        _rungs = via_rungs(config, pcb_data)
        for _r, (_d, _h) in enumerate(_rungs, 1):
            if _sp is not None and _r == 1:
                data.blocked_vias_rungs[1] = data.blocked_vias_small
                continue
            from dataclasses import replace as _dc_replace
            _rd = precompute_net_obstacles(
                pcb_data, net_id,
                _dc_replace(config, via_size=_d, via_drill=_h),
                extra_clearance, diagonal_margin, _small_pass=True, _items=_items)
            _cells = [_rd.blocked_vias]
            if len(_rd.blocked_via_spans):
                _cells.append(expand_via_spans(_rd.blocked_via_spans))
            _cat = [a for a in _cells if len(a)]
            data.blocked_vias_rungs[_r] = (_unique_rows(*_cat) if _cat
                                           else np.empty((0, 2), dtype=np.int32))
    if not _small_pass:
        # A STABLE identity for every cache object, armed or not. id() cannot
        # serve: CPython recycles ids, and make_local_window mints a
        # short-lived PCBData (and its caches) per tap/rescue, so a freed
        # object's id is readily handed straight to its successor. Anything
        # keying bookkeeping on id() therefore attributes one object's state to
        # another -- net_cost._cache_for documents the same hazard for boards.
        # Measured: an id-keyed residency tracker misattributed cache objects
        # and made a repair fire on the wrong ones.
        data._cache_uid = next(_UID)
    if _LEDGER is not None and not _small_pass:
        data._audit_serial = data._cache_uid
        _LEDGER["meta"][data._audit_serial] = (net_id, _ledger_site(depth=2))
    return data


def _collect_segment_obstacles(seg, coord: GridCoord, layer_idx: int,
                                track_margin_mm: float,
                                blocked_cells: List["np.ndarray"],
                                blocked_vias: List["np.ndarray"],
                                via_block_mm: float):
    """Collect segment obstacle SPANS into lists (no obstacle map modification).

    Both keep-outs are an exact capsule measured from the REAL float segment
    (handles off-grid endpoints + diagonals): the track at `track_margin_mm`, the
    via at `via_block_mm`. Matches build_base's _add_segment_obstacle.

    #815: appends SPANS, not cells -- `blocked_cells` receives (K, 4)
    [gx, gy_lo, gy_hi, layer] and `blocked_vias` (K, 3) [gx, gy_lo, gy_hi].
    The lists are therefore the span accumulators, not the cell ones.
    """
    # #815: SPAN form. Same membership as segment_blocked_cells_array (both
    # derive from routing_utils._capsule_mask, so they cannot disagree), at
    # ~5.2x less memory -- which is what lets the capsule memo hold a working
    # set the cell form evicted. Rust expands these when stamping.
    spans = segment_blocked_spans(seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                                  track_margin_mm, coord.grid_step)
    if len(spans):
        rows = np.empty((len(spans), 4), dtype=np.int32)
        rows[:, :3] = spans
        rows[:, 3] = layer_idx
        blocked_cells.append(rows)

    vspans = segment_blocked_spans(
        seg.start_x, seg.start_y, seg.end_x, seg.end_y, via_block_mm, coord.grid_step)
    if len(vspans):
        blocked_vias.append(vspans)


def _collect_via_obstacles(via, coord: GridCoord, num_layers: int, reach, pair_margin,
                            blocked_cells: List["np.ndarray"],
                            blocked_vias: List["np.ndarray"],
                            routing_layers=None):
    """Collect a via's keep-out cells into the lists (no obstacle map modification): the one via stamp of the
    search's maps, obstacle_map.via_keepout_cells (REACH in mm; PAIR_MARGIN for a pair's centreline map)."""
    from obstacle_map import via_keepout_cells
    rows, vias = via_keepout_cells(via, coord, num_layers, reach, routing_layers, pair_margin=pair_margin)
    for layer_idx, cells in rows:
        out = np.empty((len(cells), 3), dtype=np.int32)
        out[:, :2] = cells
        out[:, 2] = layer_idx
        blocked_cells.append(out)
    blocked_vias.append(np.asarray(vias, dtype=np.int32))


def overlaid_cells(obstacles, pcb_data: PCBData, net_id: int, config: GridRouteConfig,
                   cache: Dict[int, NetObstacleData]) -> List["np.ndarray"]:
    """The track cells to take off `obstacles`, the map `net_id` is about to be
    routed on (its own copper out of it already), so that it can leave its pads
    across those of other parts they lie on as the board is given
    (PCBData.overlaid_pads). No via cell is among them.

    Only for a pad with no free cell of its own: a shunt's pad with a small one
    on it is reached beside the small one, and a track across that would shut
    in the only way the small one has.

    Rows the map holds and no others, so putting them back balances: where the
    foreign pad is in the base map, those the build recorded for it; where its
    net has an entry in `cache` (the entries laid over the base), those of the
    entry's that it alone blocks: a cell that another pad or a via of its net
    blocks too is one row there, and stays. A net this step does not route is
    in both."""
    pairs = pcb_data.overlaid_pads(net_id)
    if not pairs:
        return []
    from net_queries import expand_pad_layers
    from single_ended_routing import _free_on_pad_cells
    coord, layer_map = GridCoord(config.grid_step), {n: i for i, n in enumerate(config.layers)}

    def shut(pad):
        on = [layer_map[n] for n in expand_pad_layers(pad.layers, config.layers) if n in layer_map]
        at = coord.to_grid(pad.global_x, pad.global_y)
        return all(obstacles.is_blocked(*at, li)
                   and not _free_on_pad_cells(pad, li, config, obstacles, coord) for li in on)

    def near(p, q, more):
        return math.hypot(p[0] - q.global_x, p[1] - q.global_y) < more + math.hypot(q.size_x, q.size_y) / 2.0 \
            + 2.0 * (config.clearance + config.track_width) + 1.0

    def entry(net, pads, vias=()):
        view, items = copy.copy(pcb_data), _NetItems()
        view.pads_by_net, items.vias = {net: pads}, list(vias)
        return precompute_net_obstacles(view, net, config, _small_pass=True, _items=items).blocked_cells

    def key(rows):
        rows = np.asarray(rows, dtype=np.int64).reshape(-1, 3)
        return (rows[:, 0] << 40) + (rows[:, 1] << 8) + rows[:, 2]
    recorded, out = getattr(pcb_data, '_net_tie_lift', None) or {}, []
    for ours, theirs in pairs.values():
        if not any(shut(p) for p in ours):
            continue
        out += recorded.get(('overlaid', id(theirs)), [])
        n = theirs.net_id
        if n in cache:
            its = entry(n, [theirs])
            rest = entry(n, [p for p in pcb_data.pads_by_net.get(n, []) if p is not theirs
                             and near((p.global_x, p.global_y), theirs, math.hypot(p.size_x, p.size_y) / 2.0)],
                         [v for v in pcb_data.vias if v.net_id == n and near((v.x, v.y), theirs, v.size)])
            out.append(its[np.isin(key(its), key(cache[n].blocked_cells)) & ~np.isin(key(its), key(rest))])
    return [a for a in out if len(a)]


def cells_about(cells: "np.ndarray", more: float) -> "np.ndarray":
    """The cells [(x, y)] no farther than `more` cells from one of `cells`, with these; none where that is less than one cell."""
    n = int(more + 1e-6)
    if not n or not len(cells):
        return np.empty((0, 2), dtype=np.int32)
    at0 = cells.min(axis=0) - n
    H, W = cells.max(axis=0) - at0 + n + 1
    runs, near, col = np.zeros((H, W + 1), dtype=np.int32), np.zeros((H, W), dtype=bool), np.arange(W)
    runs[cells[:, 0] - at0[0], cells[:, 1] - at0[1] + 1] = 1
    runs = np.cumsum(runs, axis=1)
    for d in range(-n, n + 1):              # (line by line: as far along it as the circle is wide there)
        k = int(math.sqrt(max(more * more - d * d, 0.0)) + 1e-6)
        wide = runs[:, np.minimum(col + k + 1, W)] > runs[:, np.maximum(col - k, 0)]
        near[max(d, 0):H + min(d, 0)] |= wide[max(-d, 0):H - max(d, 0)]
    return (np.argwhere(near) + at0).astype(np.int32)


def open_overlaid_cells(obstacles, rows: List["np.ndarray"], margins=()) -> None:
    """Take `rows` (`overlaid_cells`) off the map, at the price that leads a
    track out of the foreign pad the shortest way, not across it.

    `margins`: how much wider the net's track is than the one the pad is stamped
    for, in cells on each layer (`config.track_margins_for_net`). A search keeps
    such a net that far from what is shut, and with the pad off the map from
    nothing: a line of 0.145 mm ran along the pad 0.022 mm too near, where one
    of the run's 0.1 mm just clears it. So the cells that near cost the same."""
    if not rows:
        return
    for cells in rows:
        obstacles.remove_blocked_cells_batch(cells)
    dear = np.concatenate([np.asarray(a)[:, :3] for a in rows])
    about = [cells_about(dear[dear[:, 2] == li, :2], more) for li, more in enumerate(margins)]
    dear = np.concatenate([dear] + [np.column_stack([a, np.full(len(a), li)]) for li, a in enumerate(about)])
    obstacles.set_layer_proximity_batch(np.column_stack(
        [dear[:, 2], dear[:, 0], dear[:, 1],
         np.full(len(dear), int(1000 * defaults.OVERLAID_PAD_COST))]).astype(np.int32))


def _collect_pad_obstacles(pad, coord: GridCoord, layer_map: Dict[str, int],
                            config: GridRouteConfig, extra_clearance: float,
                            blocked_cells: List["np.ndarray"],
                            blocked_vias: List["np.ndarray"],
                            obs_clearance: float = None):
    """Collect pad obstacle cells into sets (no obstacle map modification).

    Uses rectangular-with-rounded-corners pattern matching other pad blocking functions.

    obs_clearance: the pad net's KiCad cross-class clearance (== config.clearance
    when no per-net map is active); priced by precompute_net_obstacles.
    """
    if obs_clearance is None:
        obs_clearance = config.clearance
    gx, gy = coord.to_grid(pad.global_x, pad.global_y)
    # Sub-cell offset of the real pad center from its grid cell (issue #70).
    off_x = pad.global_x - gx * coord.grid_step
    off_y = pad.global_y - gy * coord.grid_step
    half_width = pad.size_x / 2
    half_height = pad.size_y / 2
    # Cross-class clearance (PR392): obs_clearance already carries this pad net's
    # KiCad pairwise clearance (max(routing-side floor, its class)). Per-pad
    # local/footprint clearance override (#326 B6): this per-net CACHE is what the
    # routing loop actually consults for same-run nets' pads, so it must honor
    # pad.local_clearance exactly like _add_pad_obstacle does -- otherwise a
    # to-be-routed net's fiducial/keep-clear pad is stamped at the bare clearance
    # and every sibling net may route inside its ring.
    clearance = obs_clearance
    lc = getattr(pad, 'local_clearance', 0.0) or 0.0

    # #498 per-layer .kicad_dru rules, mirroring _add_pad_obstacle: a layer
    # rule replaces the net/class fallback; the pad's local keep-clear stays a
    # hard floor on top. Layers sharing a resolved value share one
    # rasterization -- a board without rules takes the old single-margin path.
    # A pad override REPLACES the resolved value, floored at the board
    # minimum (KiCad semantics, measured) -- parity with _add_pad_obstacle.
    def _layer_clr(layer_name):
        return config.pad_override_clearance(
            config.layer_clearance(layer_name, clearance, pad=pad), pad, layer=layer_name)

    def _clr_groups(expanded):
        # keyed by reach past the pad (the stamped track's half-width plus
        # the clearance, #1736) and the extra clearance on the layer (#1729),
        # as _add_pad_obstacle's
        groups = {}
        for l in expanded:
            li = layer_map.get(l)
            if li is not None:
                groups.setdefault((config.stamp_track_width(l) / 2 + _layer_clr(l),
                                   extra_on_layer(extra_clearance, l)),
                                  []).append(li)
        return groups

    def _via_clr(expanded):
        # a via's DRILL keeps the board's copper-to-hole floor off the pad
        # too (obstacle_map._via_hole_copper_floor), as _add_pad_obstacle's
        # and, as there, the pad's mask opening on either outer side
        from mask_openings import keep as mask_keep
        from obstacle_map import _via_hole_copper_floor
        return max(max((_layer_clr(l) for l in expanded if l.endswith('.Cu')),
                       default=config.pad_override_clearance(clearance, pad)),
                   _via_hole_copper_floor(config), mask_keep(pad, None, config.via_size))

    clearance = config.pad_override_clearance(clearance, pad)

    # (a track's steps are measured round the pad's corners, a via takes none, as in _add_pad_obstacle. On a pair's
    # centreline map (extra_clearance > 0) the legs stand off the cells: half a cell more for that)
    steps, more = ((), config.grid_step / 2) if extra_clearance > 0 else (ALL_STEPS, 0.0)

    # Custom comb/finger pads: rasterize the real copper polygon(s), leaving the
    # finger channels open, instead of the bounding box (issue #188). This is the
    # per-net obstacle CACHE the routing loop actually uses, so the fix must live
    # here as well as in _add_pad_obstacle.
    pad_polys = getattr(pad, 'polygons', None)
    if pad_polys:
        from obstacle_map import (_rasterize_polygon_box, _box_masked_cells,
                                  polygon_pad_track_mask)
        expanded_layers = expand_pad_layers(pad.layers, config.layers)
        clr_groups = _clr_groups(expanded_layers)
        on_copper = any(l.endswith('.Cu') for l in expanded_layers)
        via_margin = (config.via_size / 2 + _via_clr(expanded_layers) + more
                      + config.via_hole_extra(_via_clr(expanded_layers), pad=pad))
        for poly in pad_polys:
            for (g_clr, g_ex), g_idxs in clr_groups.items():
                margin = g_clr + g_ex
                _raster = polygon_pad_track_mask(poly, coord, margin, config.grid_step / 2)
                if _raster is not None:
                    gx_lo, gy_lo, nx, m = _raster
                    if m.any():
                        gxs, gys = _box_masked_cells(gx_lo, gy_lo, nx, m)
                        cells = np.column_stack([gxs, gys])
                        for li in g_idxs:
                            rows = np.empty((len(cells), 3), dtype=np.int32)
                            rows[:, :2] = cells
                            rows[:, 2] = li
                            blocked_cells.append(rows)
            if on_copper:
                vgx_lo, vgy_lo, vnx, vny, vin, ved = _rasterize_polygon_box(
                    poly, coord, via_margin)
                if vin is not None:
                    vm = vin | (ved <= via_margin - GRID_TIE_EPS)
                    if vm.any():
                        vgxs, vgys = _box_masked_cells(vgx_lo, vgy_lo, vnx, vm)
                        blocked_vias.append(np.column_stack([vgxs, vgys]))
        return

    # Corner radius based on pad shape (circle/oval use min dimension, roundrect uses rratio)
    if pad.shape in ('circle', 'oval'):
        corner_radius = min(half_width, half_height)
    elif pad.shape == 'roundrect':
        corner_radius = pad.roundrect_rratio * min(pad.size_x, pad.size_y)
    else:
        corner_radius = 0

    expanded_layers = expand_pad_layers(pad.layers, config.layers)

    # Batched rasterization (issue #35): same cell sets as the generator
    # (pad_blocked_cells_array is bit-identical to iter_pad_blocked_cells)
    for (g_clr, g_ex), g_idxs in _clr_groups(expanded_layers).items():
        cells = pad_blocked_cells_array(gx, gy, half_width, half_height,
                                        g_clr + g_ex,
                                        config.grid_step, corner_radius, more,
                                        off_x=off_x, off_y=off_y,
                                        rotation_deg=pad.rect_rotation, steps=steps)
        for layer_idx in g_idxs:
            rows = np.empty((len(cells), 3), dtype=np.int32)
            rows[:, :2] = cells
            rows[:, 2] = layer_idx
            blocked_cells.append(rows)

    # Via blocking around pads
    if any(layer.endswith('.Cu') for layer in expanded_layers):
        via_margin = (config.via_size / 2 + _via_clr(expanded_layers) + more
                      + config.via_hole_extra(_via_clr(expanded_layers), pad=pad))
        blocked_vias.append(pad_blocked_cells_array(gx, gy, half_width, half_height,
                                                    via_margin, config.grid_step, corner_radius, more,
                                                    off_x=off_x, off_y=off_y,
                                                    rotation_deg=pad.rect_rotation))


def precompute_all_net_obstacles(pcb_data: PCBData, net_ids: List[int], config: GridRouteConfig,
                                   extra_clearance: float = 0.0,
                                   diagonal_margin: float = defaults.DIAGONAL_MARGIN) -> Dict[int, NetObstacleData]:
    """Pre-compute obstacles for all nets to route.

    This is called once at the start of routing to build a cache that
    dramatically speeds up per-route obstacle building.

    Args:
        pcb_data: PCB data structure
        net_ids: List of net IDs to precompute obstacles for
        config: Routing configuration
        extra_clearance: Additional clearance (for diff pair routing)
        diagonal_margin: Extra margin for via blocking near diagonal segments

    Returns:
        Dict mapping net_id to NetObstacleData
    """
    index = None
    if getattr(config, 'via_span', None):                # #1842: the span's view
        from via_span import obstacle_board as _span_board
        pcb_data = _span_board(pcb_data, config)
    elif len(net_ids) > 1:
        index = _index_net_items(pcb_data)
    cache: Dict[int, NetObstacleData] = {}
    for net_id in net_ids:
        cache[net_id] = precompute_net_obstacles(
            pcb_data, net_id, config, extra_clearance, diagonal_margin,
            _items=(index.get(net_id, _NO_ITEMS) if index is not None else None))
    return cache


def add_net_obstacles_from_cache(obstacles: GridObstacleMap, cache_data: NetObstacleData):
    """Add a net's obstacles from cache using batch operations.

    This is much faster than the traditional per-segment/via/pad approach
    because it uses batch FFI calls instead of individual cell additions.

    Args:
        obstacles: The obstacle map to add to
        cache_data: Pre-computed NetObstacleData for the net
    """
    if _LEDGER is not None:
        _ledger_cache_op("add", obstacles, cache_data)
    if len(cache_data.blocked_cells) > 0:
        # Pass numpy array directly to Rust (no conversion needed)
        obstacles.add_blocked_cells_batch(cache_data.blocked_cells)
    if len(cache_data.blocked_vias) > 0:
        obstacles.add_blocked_vias_batch(cache_data.blocked_vias)
    # #815: segment keep-outs, expanded in Rust. Must be mirrored EXACTLY by
    # remove_net_obstacles_from_cache or cells leak blocked.
    _cs = getattr(cache_data, 'blocked_cell_spans', None)
    if _cs is not None and len(_cs) > 0:
        obstacles.add_blocked_cell_spans_batch(_cs)
    _vs = getattr(cache_data, 'blocked_via_spans', None)
    if _vs is not None and len(_vs) > 0:
        obstacles.add_blocked_via_spans_batch(_vs)
    _small = getattr(cache_data, 'blocked_vias_small', None)
    _rungs = getattr(cache_data, 'blocked_vias_rungs', None) or {}
    if _small is not None and len(_small) > 0 and 1 not in _rungs:
        obstacles.add_blocked_vias_small_batch(_small)
    # #530: the per-net via rungs (rung 1 may BE the small map above).
    for _r, _cells in sorted(_rungs.items()):
        if _cells is not None and len(_cells) > 0:
            obstacles.add_blocked_vias_rung_batch(_r, _cells)
    if _CELL_WATCH != []:
        ledger_cell_watch(obstacles, "cache-add " + _ledger_site(depth=2, frames=3))


def remove_net_obstacles_from_cache(obstacles: GridObstacleMap, cache_data: NetObstacleData):
    """Remove a net's obstacles from the map using batch operations.

    Used to temporarily remove a net's obstacles before routing it,
    so the router can use the net's own stubs/pads as endpoints.

    Args:
        obstacles: The obstacle map to remove from
        cache_data: Pre-computed NetObstacleData for the net
    """
    if _LEDGER is not None:
        _ledger_cache_op("remove", obstacles, cache_data)
    if len(cache_data.blocked_cells) > 0:
        obstacles.remove_blocked_cells_batch(cache_data.blocked_cells)
    if len(cache_data.blocked_vias) > 0:
        obstacles.remove_blocked_vias_batch(cache_data.blocked_vias)
    # #815: exact mirror of the add above -- same arrays, same order.
    _cs = getattr(cache_data, 'blocked_cell_spans', None)
    if _cs is not None and len(_cs) > 0:
        obstacles.remove_blocked_cell_spans_batch(_cs)
    _vs = getattr(cache_data, 'blocked_via_spans', None)
    if _vs is not None and len(_vs) > 0:
        obstacles.remove_blocked_via_spans_batch(_vs)
    _small = getattr(cache_data, 'blocked_vias_small', None)
    _rungs = getattr(cache_data, 'blocked_vias_rungs', None) or {}
    if _small is not None and len(_small) > 0 and 1 not in _rungs:
        obstacles.remove_blocked_vias_small_batch(_small)
    # #530: exact mirror of the add above -- same arrays, same order.
    for _r, _cells in sorted(_rungs.items()):
        if _cells is not None and len(_cells) > 0:
            obstacles.remove_blocked_vias_rung_batch(_r, _cells)
    if _CELL_WATCH != []:
        ledger_cell_watch(obstacles, "cache-remove " + _ledger_site(depth=2, frames=3))


def build_working_obstacle_map(base_obstacles: GridObstacleMap,
                                 net_obstacles_cache: Dict[int, NetObstacleData]) -> GridObstacleMap:
    """Build a working obstacle map with base + all cached net obstacles.

    This creates a complete obstacle map at startup that can be incrementally
    updated during routing (remove current net, add new route segments).

    Args:
        base_obstacles: Base obstacle map with static obstacles
        net_obstacles_cache: Pre-computed obstacles for all nets to route

    Returns:
        Working obstacle map ready for incremental updates
    """
    working = base_obstacles.clone_fresh()
    ledger_set_working_map(working)  # no-op unless KICAD_OBSTACLE_LEDGER=1 (#309)
    for net_id, cache_data in net_obstacles_cache.items():
        add_net_obstacles_from_cache(working, cache_data)
    return working


#: how many cells `class_rest` keeps for a board (12 bytes each at most)
_REST_KEPT = 16_000_000
_VIA_AT = attrgetter('x', 'y', 'size', 'drill', 'layers')
_SEG_AT = attrgetter('start_x', 'start_y', 'end_x', 'end_y', 'width', 'layer')


#: [(map, nets)]: the maps `class_rest` is closed in at the moment
_CLOSED = []


def block_class_rest(obstacles, pcb_data: PCBData, net_ids, config: GridRouteConfig) -> list:
    """`class_rest` closed in `obstacles`: the calls that take each off again,
    none where a route that holds these nets has closed it in this map already
    (a pair's, round its legs'). A map of another via size that holds nothing
    yet is left alone: the search then reads the run's own, and with this in it
    alone it would read nothing else (#1070, populated_via_rungs)."""
    nets = frozenset(net_ids)
    if any(m is obstacles and nets <= held for m, held in _CLOSED):
        return []
    back = []
    for data in class_rest(pcb_data, nets, config):
        if not back:
            from obstacle_map import populated_via_rungs
            on = set(populated_via_rungs(obstacles))
            _CLOSED.append((obstacles, nets))
            back.append(_CLOSED.pop)
        if not on.issuperset(data.blocked_vias_rungs):
            data = copy.copy(data)
            data.blocked_vias_rungs = {r: v for r, v in data.blocked_vias_rungs.items() if r in on}
            if 1 not in on:
                data.blocked_vias_small = data.blocked_vias[:0]
        add_net_obstacles_from_cache(obstacles, data)
        back.append(functools.partial(remove_net_obstacles_from_cache, obstacles, data))
    return back


def class_rest(pcb_data: PCBData, net_ids, config: GridRouteConfig) -> List[NetObstacleData]:
    """WHAT NETS WHOSE CLASS ASKS MORE KEEP FROM OTHER NETS BEYOND THE SHARED
    MAP, while they route: the copper of every other net at their own clearance,
    as `add_net_obstacles_from_cache` takes it. [] for nets that ask no more than
    the map holds already (`GridRouteConfig.classes_net_by_net`), which is every
    net on a board of one class.

    KiCad keeps two nets apart by the larger of their classes' clearances. The
    shared map holds what every routed net keeps, and each net's copper at its
    own class; so a net at a high voltage sees all others at its distance, they
    see it at that, and two others nothing of it.

    The copper is the board's as it stands at this call, that in flight
    included. Left at the shared value: a pad the board ties to these nets or
    lays theirs on (PCBData.net_tie_exempt_pad_ids, overlaid_pads), and a drawn
    shape that is open to them (check_drc.graphic_open_nets) -- the map opens
    those to the net by what it stamped for them; and a hole with no copper
    round it, which is kept off by the hole's distance (#2304). What one net's
    copper closes is kept by that copper itself, for the board and the windows
    cut from it ask of the same tracks again and again."""
    mine = {int(n) for n in net_ids if n}
    if not getattr(config, 'classes_net_by_net', False) or not mine:
        return []
    # (a centreline map's settings, net_keepouts.centerline_config: the pair's reach is no clearance)
    extra = getattr(config, 'edge_extra_clearance', 0.0) or 0.0
    plain = config
    if extra:
        plain = copy.copy(config)
        plain.clearance, plain.edge_extra_clearance = config.clearance - float(extra), 0.0
    # (what the maps hold is what the run's own settings say, not those of a route already under way for these nets: `for_nets`)
    own = max(plain.net_clearances.get(n, plain.clearance) for n in mine)
    if own <= plain.shared_config().net_clearance_floor + 1e-9:
        return []
    cfg, given = copy.copy(plain), set()
    cfg.net_clearance_floor = own
    for n in mine:
        given |= set(pcb_data.net_tie_exempt_pad_ids(n) or ())
        given |= {id(theirs) for _ours, theirs in (pcb_data.overlaid_pads(n) or {}).values()}
    items = _index_net_items(pcb_data)
    for segs, vias in getattr(pcb_data, '_inflight_copper', None) or ():
        for s in segs:
            items.setdefault(s.net_id, _NetItems()).segments.append(s)
        for v in vias:
            items.setdefault(v.net_id, _NetItems()).vias.append(v)
    from check_drc import graphic_open_nets
    opened = graphic_open_nets(pcb_data)
    kept = pcb_data.__dict__.setdefault('_class_rest_kept', OrderedDict())
    geometry = (own, float(extra), tuple(sorted((getattr(extra, 'by_layer', None) or {}).items())), cfg.clearance, cfg.grid_step, cfg.via_size,
                cfg.via_drill, tuple(cfg.layers), tuple(cfg.route_reserve_width(l) for l in cfg.layers), tuple(via_rungs(cfg, pcb_data)),
                id(cfg.scoped_clearance), id(getattr(cfg, 'hole_rules', None)), id(getattr(cfg, 'area_clearance', None)))
    out = []
    for o in sorted({0, *pcb_data.nets, *items}):
        if o in mine or cfg.net_clearances.get(o, cfg.clearance) >= own - 1e-9:
            continue
        its = items.get(o) or _NetItems()
        segs = [s for s in its.segments if not (getattr(s, 'graphic', False) and mine & set(opened.get(id(s), ())))]
        pads = [p for p in pcb_data.pads_by_net.get(o, ()) if id(p) not in given and not pad_is_bare_hole(p)]
        if not (segs or its.vias or pads):
            continue
        key = geometry, o, tuple(map(_SEG_AT, segs)), tuple((*_VIA_AT(v)[:4], *(v.layers or ())) for v in its.vias), tuple(map(id, pads))
        data = kept.pop(key, None)
        if data is None:
            view, some = copy.copy(pcb_data), _NetItems()
            view.pads_by_net, some.segments, some.vias, some.filled = {o: pads}, segs, its.vias, [
                sh for sh in its.filled if not any(mine & set(opened.get(id(g), ())) for g in sh.members)]
            data = precompute_net_obstacles(view, o, cfg, extra, _items=some)
            data.held = [pads, sum(len(a) for a in (data.blocked_cells, data.blocked_vias, data.blocked_cell_spans, data.blocked_via_spans))]
            size = kept.setdefault('cells', 0)
            kept['cells'] = size + data.held[1]
        kept[key] = data
        out.append(data)
    while kept.get('cells', 0) > _REST_KEPT and len(kept) > len(out) + 1:      # (the longest unasked first)
        old = next(k for k in kept if k != 'cells')
        kept['cells'] -= kept.pop(old).held[1]
    return out


def update_net_obstacles_after_routing(pcb_data, net_id: int, result: Dict,
                                         config, net_obstacles_cache: Dict[int, NetObstacleData]):
    """Update the net obstacles cache after a successful route.

    Recomputes the net's obstacles to include the newly routed segments/vias.
    This should be called after add_route_to_pcb_data().

    Args:
        pcb_data: PCB data (already updated with new route)
        net_id: The net that was just routed
        result: Routing result dict with new_segments and new_vias
        config: Routing configuration
        net_obstacles_cache: Cache to update
    """
    # Recompute this net's obstacles (now includes the new route)
    net_obstacles_cache[net_id] = precompute_net_obstacles(
        pcb_data, net_id, config,
        extra_clearance=0.0, diagonal_margin=defaults.DIAGONAL_MARGIN
    )


def refresh_net_obstacles(working_obstacles, net_obstacles_cache, pcb_data,
                          config, net_ids) -> None:
    """Bring the working map's view of `net_ids` back in line with the copper
    that is on the board NOW: remove each net's current entry, recompute it
    from `pcb_data`, add the new entry. This is the single-ended loop's
    contract after every commit (and rip_up_net's / restore_net's after
    every rip and restore), spelled once.

    #806: the diff-pair engine committed copper at eight sites without doing
    this, so a routed pair's entry stayed the pre-route (stubs-only) one it
    was built with. The ref-count invariants A/B/C held -- the stale entry
    was removed and re-added in balance -- while measured on
    dual_ipex_csi_interposer 30862 of 47448 cells the board's copper owned
    were NOT blocked in the map a ripped victim's reroute searched.

    A net absent from the cache gets an entry (mirrors rip_up_net, which
    recomputes unconditionally), so restored copper of a net the run had not
    tracked is stamped rather than silently invisible. No-op when the caller
    has no persistent map (GUI dry paths, tests).
    """
    if working_obstacles is None or net_obstacles_cache is None:
        return
    config = config.shared_config()     # (a pair's own settings, #1936)
    for nid in net_ids:
        if nid in net_obstacles_cache:
            remove_net_obstacles_from_cache(working_obstacles, net_obstacles_cache[nid])
        net_obstacles_cache[nid] = precompute_net_obstacles(pcb_data, nid, config)
        add_net_obstacles_from_cache(working_obstacles, net_obstacles_cache[nid])


def committed_net_ids(result, own_ids) -> list:
    """The nets a committed route result put copper on: `own_ids` (the pair's
    P and N, or the one net) first, then every other net its new segments and
    vias carry. What a caller passes to refresh_net_obstacles after
    add_route_to_pcb_data, so the working map refreshes EVERY net the commit
    touched, not just the ones it routed.

    A diff-pair result carries the pair's companion GND return vias
    (diff_pair_routing._create_gnd_vias) on the return net: the commit put
    them on the board while the refresh named only P and N, so the working
    map never blocked them. Measured on scalenode_cm4's diff-pair step with
    KICAD_OBSTACLE_AUDIT: GND the one stale entry, 1264 of its 25898 cells
    and 173 via cells unblocked -- the 7 return vias the step laid -- which a
    ripped victim's reroute or a terminal restore then searched blind to.
    Net 0 (no net) is never a cache entry and is skipped."""
    out = list(own_ids)
    seen = set(out)
    extra = set()
    for item in list((result or {}).get('new_segments') or []) + list((result or {}).get('new_vias') or []):
        nid = getattr(item, 'net_id', None)
        if nid and nid not in seen:
            extra.add(nid)
    return out + sorted(extra)


# =============================================================================
# Via Placement Obstacle Cache
# =============================================================================
# Separate cache for via placement in route_planes.py. Uses different clearance
# calculations than routing (actual segment widths vs uniform track width).

@dataclass
class ViaPlacementObstacleData:
    """Cached obstacle data for via placement (used by route_planes.py).

    Stores blocked via positions and routing cells per layer for incremental
    updates when ripping up nets during plane via placement.
    """
    # Blocked via positions as numpy array of shape (N, 2) with columns [gx, gy]
    # May contain duplicates to match reference counting in GridObstacleMap
    blocked_vias: np.ndarray
    # Blocked routing cells per layer as dict: layer_name -> numpy array of shape (M, 2) [gx, gy]
    blocked_cells_by_layer: Dict[str, np.ndarray]


def precompute_via_placement_obstacles(
    pcb_data: PCBData,
    net_id: int,
    config: GridRouteConfig,
    all_copper_layers: List[str],
    exclude_net_id: Optional[int] = None,
) -> ViaPlacementObstacleData:
    """`_precompute_via_placement_obstacles`, composed over the board's area
    clearance rules (#1843) exactly as the builders it mirrors compose their
    stamps (`area_clearance.composed_builder`), so a net's removal from a
    shared map takes what its add stamped."""
    _area = getattr(config, 'area_clearance', None)
    if _area is None:
        return _precompute_via_placement_obstacles(pcb_data, net_id, config,
                                                    all_copper_layers, exclude_net_id)
    from area_clearance import compose_via_placement
    outer = _precompute_via_placement_obstacles(pcb_data, net_id, _area.outside_config(config),
                                                all_copper_layers, exclude_net_id)
    near = _area.regions_near(_area.net_bounds(pcb_data, net_id),
                              _area.stamp_reach(config))
    if not near:
        return outer
    inner = [_precompute_via_placement_obstacles(pcb_data, net_id,
                                                 _area.region_config(config, i),
                                                 all_copper_layers, exclude_net_id)
             if i in near else None for i in range(len(_area.regions))]
    return compose_via_placement(_area, config, all_copper_layers, outer, inner)


def _precompute_via_placement_obstacles(
    pcb_data: PCBData,
    net_id: int,
    config: GridRouteConfig,
    all_copper_layers: List[str],
    exclude_net_id: Optional[int] = None,
) -> ViaPlacementObstacleData:
    """
    Pre-compute via placement obstacle positions for a single net.

    Used for incremental updates when ripping up nets - we can quickly remove
    this net's blocked positions instead of rebuilding the entire obstacle map.

    Unlike precompute_net_obstacles (for routing), this uses actual segment widths
    for clearance calculations rather than a uniform track width.

    Args:
        pcb_data: PCB data structure
        net_id: Net ID to compute obstacles for
        config: Routing configuration
        all_copper_layers: All copper layers for routing obstacle cells
        exclude_net_id: The plane net the target maps were built around
            (build_via_obstacle_map's exclude_net_id). #543: the builders price
            net_id's copper at max(run clearance, ITS netclass clearance)
            (config.obstacle_clearance, #434) under any .kicad_dru layer rules
            (#498) -- EXCEPT the exclude net's own vias, which the via-map
            builder prices at the plain run clearance. Pass it whenever
            net_id may BE the exclude net (SharedViaMaps stamping the plane
            net's own tap vias); rip/restore callers price foreign blocker
            nets and may omit it. All-Default boards with no dru rules are
            byte-identical either way.

    Returns:
        ViaPlacementObstacleData with blocked_vias and blocked_cells_by_layer
    """
    import math
    coord = GridCoord(config.grid_step)
    # build_via_obstacle_map / build_routing_obstacle_map grow every keep-out from
    # its true place so (routing_utils.step_reach); removal must match (#208).
    from plane_obstacle_builder import ring_columns
    grown = lambda reach: step_reach(reach, config.grid_step)                                          # noqa: E731
    ring = lambda via, reach: expand_via_spans(ring_columns(via.x, via.y, grown(reach), coord))        # noqa: E731
    # #543: mirror the builders' cross-class pricing (see exclude_net_id above).
    _own = exclude_net_id is not None and net_id == exclude_net_id
    obs_clr = config.clearance if _own else config.obstacle_clearance(net_id)
    _obs_net = None if _own else net_id     # #1491: a foreign net's rules in file order

    # Collect blocked positions as numpy chunks (one per segment/via stamp), then
    # concatenate. Duplicate counts are preserved - the obstacle maps are REFERENCE
    # COUNTED, so a net's removal must remove EXACTLY the cell multiset its add
    # stamped, or ripping it drives shared cells' counts to zero and wrongly
    # unblocks copper a present net still needs (issue #208). So these stamps mirror
    # the add side cell-for-cell: build_via_obstacle_map and build_routing_obstacle_map
    # both use the exact capsule (segment_blocked_cells_array) for segments -- NOT the
    # bresenham-line + circle this used to use, which stamped a disc at every line
    # cell and over-counted a near cell ~7x, so removal over-decremented by ~7x.
    via_chunks: List["np.ndarray"] = []
    cell_chunks: Dict[str, List["np.ndarray"]] = {layer: [] for layer in all_copper_layers}
    track_w_by_layer = {layer: config.get_track_width(layer) for layer in all_copper_layers}

    # Process this net's segments - they block via placement (all layers) and
    # routing (own layer).
    for seg in pcb_data.segments:
        if seg.net_id != net_id:
            continue
        # Via map: capsule at via_size/2 + seg/2 + clearance, grown (== build_via_obstacle_map's).
        # #543: the net's class clearance under the seg's layer rule (#434/#498),
        # exactly as build_via_obstacle_map prices this segment.
        via_margin = grown(config.via_size / 2 + seg.width / 2
                           + config.layer_clearance(seg.layer, obs_clr, _obs_net)
                           + config.via_hole_extra(config.layer_clearance(seg.layer, obs_clr, _obs_net)))
        via_chunks.append(segment_blocked_cells_array(
            seg.start_x, seg.start_y, seg.end_x, seg.end_y, via_margin, config.grid_step))
        # Routing map: capsule at the per-layer track width, NO cushion (== _add_segment_routing_obstacle).
        if seg.layer in cell_chunks:
            route_margin = (track_w_by_layer[seg.layer] / 2 + seg.width / 2
                            + config.layer_clearance(seg.layer, obs_clr, _obs_net))
            cell_chunks[seg.layer].append(segment_blocked_cells_array(
                seg.start_x, seg.start_y, seg.end_x, seg.end_y, route_margin, config.grid_step))

    # Process this net's vias - they block via placement and routing on all layers.
    for via in pcb_data.vias:
        if via.net_id != net_id:
            continue
        # Via map: the via-via ring (== build_via_obstacle_map's).
        # #543: stack-max class clearance for foreign vias, run clearance for the
        # exclude net's own.
        gx, gy = coord.to_grid(via.x, via.y)
        _stack = config.stack_clearance(obs_clr, _obs_net)
        via_chunks.append(ring(via, via.size / 2 + config.via_size / 2 + _stack
                               + config.via_hole_extra(_stack, via)))
        # Via map: drill hole-to-hole keepout, stamped IN ADDITION to the via-via
        # disc by _add_drill_hole_via_obstacles (== block_via_cells_near_drills, a
        # float-centre disc, strict <). Removing it too keeps the via map exactly in
        # sync -- without it the ripped via leaves a stale drill keepout (#208).
        h2h = getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0
        if h2h > 0 and via.drill > 0:
            req = grown(via.drill / 2.0 + config.via_drill / 2.0 + h2h)
            # tie -> OPEN, mirroring block_via_cells_near_drills (see above)
            req_sq = (req - GRID_TIE_EPS) ** 2
            de = coord.to_grid_dist_safe(req) + 1  # ceil + 1-cell bbox margin (matches source)
            doff = np.arange(-de, de + 1)
            dxg, dyg = np.meshgrid(doff, doff, indexing="ij")
            cx = (gx + dxg) * config.grid_step
            cy = (gy + dyg) * config.grid_step
            dmask = ((cx - via.x) ** 2 + (cy - via.y) ** 2) < req_sq
            via_chunks.append(
                np.column_stack([(gx + dxg)[dmask], (gy + dyg)[dmask]]).astype(np.int32))
        # Routing map: the ring at the per-layer track width (==
        # build_routing_obstacle_map's via loop). The via spans all layers.
        for layer in all_copper_layers:
            cell_chunks[layer].append(ring(via, via.size / 2 + track_w_by_layer[layer] / 2
                                           + config.layer_clearance(layer, obs_clr, _obs_net)))  # #543 (#434/#498)

    # Concatenate chunks into the final arrays (keep duplicates for reference counting)
    if via_chunks:
        blocked_vias_arr = np.concatenate(via_chunks).astype(np.int32, copy=False)
    else:
        blocked_vias_arr = np.empty((0, 2), dtype=np.int32)

    blocked_cells_arrays = {}
    for layer, chunks in cell_chunks.items():
        if chunks:
            blocked_cells_arrays[layer] = np.concatenate(chunks).astype(np.int32, copy=False)
        else:
            blocked_cells_arrays[layer] = np.empty((0, 2), dtype=np.int32)

    return ViaPlacementObstacleData(
        blocked_vias=blocked_vias_arr,
        blocked_cells_by_layer=blocked_cells_arrays
    )

