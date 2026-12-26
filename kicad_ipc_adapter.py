"""KiCad IPC adapter — centralises all `kipy` (kicad-python) interaction.

This is the only module that imports kipy. Every other file in the plugin
talks to KiCad through the helpers here so the public surface stays small
and any kicad-python API drift only needs to be patched in one place.

Coordinate model
----------------
kipy uses `Vector2` with `from_xy_mm()` / `.x_mm` / `.y_mm` helpers. Internal
units are nanometres but we never expose them; the rest of the codebase deals
in millimetres throughout (see kicad_parser.PCBData).

Layer model
-----------
kipy exposes layers as the `BoardLayer` enum (`BL_F_Cu`, `BL_B_Cu`,
`BL_In1_Cu` … `BL_In30_Cu`, `BL_F_SilkS`, `BL_B_SilkS`, `BL_Edge_Cuts`,
`BL_User_1` … `BL_User_9`). The rest of the codebase uses KiCad's string
layer names ("F.Cu", "In1.Cu", "F.SilkS", ...) so we keep two dicts that
translate either direction.

Nets
----
kipy `Track` / `Via` carry a `.net` attribute that is a `Net` *object*, not a
numeric code. The router speaks in net_id ints, so `NetMap` looks up nets by
id (with name fallback) and caches the mapping.

Commit model
------------
Multiple item creations are batched into a single commit so KiCad treats the
whole route as one undo step:

    with begin_commit(board) as commit:
        commit.add_tracks([...])
        commit.add_vias([...])
        commit.add_shapes([...])
    # commit pushed on context exit; KiCad refreshes automatically
"""

from __future__ import annotations

import threading
from contextlib import contextmanager
from typing import Iterable, Optional


# --- kipy imports -----------------------------------------------------------
# kipy is only installed inside KiCad's per-plugin venv, so we import on
# first use and give a clear error if someone tries to use this module
# outside KiCad. Lazily cached in `_kipy` so subsequent calls are free.

_kipy = None  # set by _ensure_kipy() on first call


def _ensure_kipy():
    """Import kipy once, cache the modules we use, and return the cache."""
    global _kipy
    if _kipy is not None:
        return _kipy
    try:
        import kipy  # noqa: F401  (exposed as _kipy.kipy)
        from kipy import board_types as bt
        from kipy import geometry as geom
    except ImportError as e:
        raise ImportError(
            f"kicad-python (kipy) could not be imported ({e}). This plugin "
            "runs as a KiCad IPC plugin (KiCad 10 and later) and requires "
            "the `kicad-python` package. If you're running the plugin from "
            "KiCad's PCM, KiCad should provision a venv automatically. If "
            "you're running standalone, `pip install kicad-python>=0.9.0`."
        ) from e

    class _Cache:
        pass
    c = _Cache()
    c.kipy = kipy
    c.BoardLayer = bt.BoardLayer
    c.Track = bt.Track
    c.Via = bt.Via
    c.BoardShape = bt.BoardShape
    c.Vector2 = geom.Vector2
    # Zone-related types are imported lazily on first zone construction
    # so plugins that never touch the planes tab don't trigger the import.
    c._zone_types = None
    _kipy = c
    return _kipy


def _zone_types():
    """Lazy import of zone-related types (Zone, ZoneType, PolyLine, ...).

    Kept separate so callers that only route tracks/vias don't pay the
    import cost or break if a kicad-python release moves zone classes around.
    """
    c = _ensure_kipy()
    if c._zone_types is None:
        from kipy.board_types import Zone, ZoneType
        from kipy.geometry import PolyLine, PolyLineNode, PolygonWithHoles
        c._zone_types = (Zone, ZoneType, PolyLine, PolyLineNode, PolygonWithHoles)
    return c._zone_types


# --- Connection -------------------------------------------------------------
# A single IPC connection is reused across the plugin's lifetime — kipy uses
# a synchronous, single-threaded protobuf socket, and we never spawn multiple
# `KiCad()` clients per process.

_KICAD_SINGLETON = None
#: How long a call waits for KiCad's answer. kicad-python's own 2 s are too
#: few: KiCad 11 takes 1 ms for each new track, so a step of 2000 tracks
#: failed ("Error receiving reply from KiCad: Timed out") while KiCad was
#: still laying them, and a busy KiCad answers no faster.
ANSWER_MS = 120_000
#: New and changed items go in messages of this many, a second's work each.
ITEMS_A_MESSAGE = 1000
# Serialises IPC calls across threads. kipy uses an NNG REQ/REP socket and
# we have no published guarantee that two threads can hit the same client
# concurrently without corrupting the socket. RoutingDialog launches a
# routing worker thread that calls back into IPC (net-class lookup, etc.),
# so wrap every IPC entry point in `with ipc_lock():`.
_IPC_LOCK = threading.RLock()


@contextmanager
def ipc_lock():
    """Context manager that serialises kipy calls across threads."""
    _IPC_LOCK.acquire()
    try:
        yield
    finally:
        _IPC_LOCK.release()


def connect() -> "kipy.KiCad":
    """Open (or reuse) the IPC connection to the running KiCad instance.

    Reads `KICAD_API_SOCKET` and `KICAD_API_TOKEN` from the environment;
    KiCad sets both when it spawns an IPC plugin.
    """
    global _KICAD_SINGLETON
    if _KICAD_SINGLETON is None:
        _KICAD_SINGLETON = _ensure_kipy().kipy.KiCad(timeout_ms=ANSWER_MS)
    return _KICAD_SINGLETON


def get_board(kicad: Optional["kipy.KiCad"] = None):
    """Return the currently-open PCB, or None if no board is open."""
    if kicad is None:
        kicad = connect()
    try:
        with ipc_lock():
            return kicad.get_board()
    except Exception:
        return None


def save_board_snapshot(path: str, kicad: Optional["kipy.KiCad"] = None) -> None:
    """Write a copy of the live board to *path* for analysis runs.

    Uses kipy Board.save_as(), which maps to SaveCopyOfDocument - the open
    document keeps its own file association and the user's file is never
    touched (saving over the editor's open file from a plugin crashed
    pcbnew under SWIG; the copy semantics avoid that class of problem).
    Raises on failure - callers fall back to the last saved file.
    """
    if kicad is None:
        kicad = connect()
    with ipc_lock():
        board = kicad.get_board()
        if board is None:
            raise RuntimeError("no board is open")
        held = _hold_project_file(kicad)
        make_way_for_rules(path)
        board.save_as(path, overwrite=True, include_project=False)
        _restore_project_file(held)


def make_way_for_rules(path: str) -> None:
    """Remove the rules file an earlier copy left beside PATH. KiCad 11 writes
    the open board's `.kicad_dru` beside each copy it saves, and 11.0.0-rc1
    fails the whole save where one is there, `overwrite` or not: the second
    copy to one name was never written."""
    import os
    try:
        os.remove(os.path.splitext(path)[0] + '.kicad_dru')
    except OSError:
        pass


def _hold_project_file(kicad):
    """(path, bytes) of the open board's .kicad_pro, or None.

    A GUI KiCad 11 (11.0.0-rc1, measured) REWRITES the open project's
    .kicad_pro from the settings it loaded whenever a copy of the board is
    saved -- SaveCopyOfDocument, even with include_project=False -- so
    every floor, net class and kicad_routing_tools record this plugin had
    written into the file since the project was opened vanished on the next
    snapshot (the oracle's staging, the exact fill, a child run's input):
    a route step's floors were gone five seconds after it wrote them.
    kicad-cli's headless api-server does not do it."""
    import os
    try:
        board_path = get_board_full_path(kicad)
        if not board_path:
            return None
        pro = os.path.splitext(board_path)[0] + ".kicad_pro"
        with open(pro, "rb") as fh:
            return pro, fh.read()
    except Exception:                                            # noqa: BLE001
        return None


def _restore_project_file(held) -> bool:
    """Write HELD's bytes back over the project when a save changed it (see
    _hold_project_file); True when it did. Said only where a step's rules
    are not KiCad's as well (set_live_rules): then a reload is needed."""
    if not held:
        return False
    pro, before = held
    try:
        with open(pro, "rb") as fh:
            if fh.read() == before:
                return False
        tmp = pro + ".krt-restore"
        with open(tmp, "wb") as fh:
            fh.write(before)
        import os
        os.replace(tmp, pro)
        if _RULES_LEFT[0]:
            print(f"(KiCad rewrote {pro} from the settings it loaded when the "
                  f"board was saved to a copy; the plugin's floors "
                  f"are restored -- reload the project so KiCad uses them)")
        return True
    except OSError as e:
        print(f"WARNING: KiCad rewrote {pro} on a board snapshot and it could "
              f"not be restored ({e}); the floors and records this plugin "
              f"wrote there are lost until a step writes them again")
        return False


def ping(kicad: Optional["kipy.KiCad"] = None, timeout: float = 1.0) -> bool:
    """Lightweight liveness check: returns True if KiCad is still reachable.

    The ping runs on a daemon thread with a hard timeout so a half-closed
    NNG socket (KiCad mid-shutdown) can't deadlock the dialog. If kipy's
    `get_version()` doesn't return within `timeout` seconds we treat it
    as "KiCad gone" — leaking the daemon thread is fine; it dies with
    the process.

    Without this, pinging KiCad while it was tearing down its API server
    caused both processes to wedge: kipy waited for a response that never
    arrived, and KiCad waited for our socket to close cleanly.
    """
    if kicad is None:
        kicad = connect()

    # If someone else holds the lock (a commit is in flight, or a previous
    # ping is still stuck on a half-closed socket), don't queue up — just
    # report "alive" and try again next tick. Wedging here would create a
    # growing pile of daemon threads on every heartbeat.
    if not _IPC_LOCK.acquire(blocking=False):
        return True
    try:
        result: list = [None]

        def _do_ping():
            try:
                # kipy.KiCad ships its own purpose-built ping() — cheaper
                # than get_version() and the call kipy itself recommends
                # for connectivity checks.
                if hasattr(kicad, "ping"):
                    kicad.ping()
                else:
                    kicad.get_version()
                result[0] = True
            except Exception:
                result[0] = False

        t = threading.Thread(target=_do_ping, daemon=True)
        t.start()
        t.join(timeout)
        if result[0] is None:
            # The kipy call is still sitting on the socket. Treat as gone;
            # the daemon thread will exit with the process.
            return False
        return bool(result[0])
    finally:
        try:
            _IPC_LOCK.release()
        except RuntimeError:
            # Lock wasn't held (defensive — shouldn't happen).
            pass


def close_connection(timeout: float = 1.0) -> None:
    """Close the IPC connection, releasing KiCad's end of the socket.

    kicad.close() can itself block when KiCad is mid-shutdown (it tries
    to handshake with a peer that's already tearing down). Run it on a
    daemon thread with a hard timeout so the plugin exit path is never
    held up. Safe to call multiple times.
    """
    global _KICAD_SINGLETON
    if _KICAD_SINGLETON is None:
        return
    target = _KICAD_SINGLETON
    _KICAD_SINGLETON = None

    def _do_close():
        try:
            if hasattr(target, "close"):
                target.close()
        except Exception:
            pass

    t = threading.Thread(target=_do_close, daemon=True)
    t.start()
    t.join(timeout)
    # If t is still alive, we let it die with the process; the OS will
    # drop the socket when this process exits.


def get_board_full_path(kicad: Optional["kipy.KiCad"] = None) -> Optional[str]:
    """Best-effort absolute filesystem path to the open PCB.

    kipy.Board.name only returns the basename. The directory lives on the
    DocumentSpecifier returned by `get_open_documents(DOCTYPE_PCB)` —
    specifically `doc.project.path` on kicad-python 0.7. Returns None if
    the joined path doesn't exist on disk.
    """
    import os
    if kicad is None:
        kicad = connect()
    try:
        from kipy.proto.common.types import DocumentType  # type: ignore
    except Exception:
        return None
    try:
        with ipc_lock():
            docs = list(kicad.get_open_documents(DocumentType.DOCTYPE_PCB))  # type: ignore[attr-defined]
    except Exception:
        return None

    for doc in docs or []:
        basename = getattr(doc, "board_filename", "") or ""
        proj = getattr(doc, "project", None)
        proj_path = getattr(proj, "path", "") if proj is not None else ""
        if not (basename and proj_path):
            continue
        # Try project.path/basename first; fall back to its dirname (some
        # releases put the .kicad_pro file path in project.path instead of
        # the project directory).
        for candidate in (os.path.join(proj_path, basename),
                          os.path.join(os.path.dirname(proj_path), basename)):
            if os.path.isfile(candidate):
                return candidate
    return None


# --- Coordinate helpers -----------------------------------------------------

def vec_mm(x_mm: float, y_mm: float):
    """Construct a kipy Vector2 from millimetre coordinates.

    ROUNDS to the nearest nanometre; deliberately NOT `Vector2.from_xy_mm`,
    whose `kipy.util.from_mm` is a bare `int(value_mm * 1_000_000)` and so
    TRUNCATES. 66.1mm is 66099999.99999999 in binary float, which truncates to
    66099999 nm -- every coordinate whose mm value is not exactly representable
    lands 1 nm short, on every track, via and shape this plugin emits.

    This is the SWIG side's #493 `FromMM` bug in kipy's clothing (see the
    project notes: "mm_to_iu, not FromMM: FromMM truncates"). Measured, before
    this fix: a GUI/CLI replay of nano_eeprom_prog through
    tests/gui_parity/replay_plan_vs_run.py graded EQUIVALENT rather than
    IDENTICAL -- 6 segments 1 nm off on the three y-values (66.1, 65.6, 64.6)
    that float cannot hold exactly. 1 nm is far below any DRC or fab threshold,
    but it is a real coordinate fork between the two fronts, and A* tie-breaks
    are exactly the place a sub-nanometre difference stops being invisible.
    """
    return _ensure_kipy().Vector2.from_xy(_mm_to_nm(x_mm), _mm_to_nm(y_mm))


def _mm_to_nm(v: float) -> int:
    """Convert millimetres to the integer nanometres kipy expects on the wire."""
    return int(round(v * 1_000_000))


# --- Layer mappings ---------------------------------------------------------

def _build_layer_maps():
    """Build dicts that translate between KiCad string layer names and the
    `BoardLayer` enum kipy exposes. Returns (name_to_bl, bl_to_name).
    """
    BoardLayer = _ensure_kipy().BoardLayer
    name_to_bl: dict[str, "BoardLayer"] = {
        "F.Cu": BoardLayer.BL_F_Cu,
        "B.Cu": BoardLayer.BL_B_Cu,
        "F.SilkS": BoardLayer.BL_F_SilkS,
        "B.SilkS": BoardLayer.BL_B_SilkS,
        "F.Mask": BoardLayer.BL_F_Mask,
        "B.Mask": BoardLayer.BL_B_Mask,
        "F.Paste": BoardLayer.BL_F_Paste,
        "B.Paste": BoardLayer.BL_B_Paste,
        "Edge.Cuts": BoardLayer.BL_Edge_Cuts,
        # #2104: inner-layer board text is moved here (an inner layer has
        # no silkscreen), as kicad_parser.copper_text_destination answers.
        "Cmts.User": BoardLayer.BL_Cmts_User,
    }
    for i in range(1, 31):
        attr = f"BL_In{i}_Cu"
        bl = getattr(BoardLayer, attr, None)
        if bl is not None:
            name_to_bl[f"In{i}.Cu"] = bl
    for i in range(1, 10):
        attr = f"BL_User_{i}"
        bl = getattr(BoardLayer, attr, None)
        if bl is not None:
            name_to_bl[f"User.{i}"] = bl

    bl_to_name = {bl: name for name, bl in name_to_bl.items()}
    return name_to_bl, bl_to_name


_LAYER_MAPS_CACHE = None


def layer_maps():
    """Return cached (name_to_bl, bl_to_name) dicts."""
    global _LAYER_MAPS_CACHE
    if _LAYER_MAPS_CACHE is None:
        _LAYER_MAPS_CACHE = _build_layer_maps()
    return _LAYER_MAPS_CACHE


def layer_id_for(name: str):
    """Translate a string layer name → kipy BoardLayer enum.

    Falls back to BL_F_Cu (with a warning print) for unknown names so the
    write path doesn't crash mid-route on a typo.
    """
    name_to_bl, _ = layer_maps()
    bl = name_to_bl.get(name)
    if bl is None:
        print(f"Warning: unknown layer name '{name}', defaulting to F.Cu")
        return name_to_bl["F.Cu"]
    return bl


def layer_name_for(bl) -> str:
    """Translate a kipy BoardLayer enum → string layer name."""
    _, bl_to_name = layer_maps()
    return bl_to_name.get(bl, "F.Cu")


# --- Net lookup -------------------------------------------------------------

class NetMap:
    """Name → kipy Net lookup for one board read.

    PCBData uses synthetic integer net_ids that don't correspond to
    kipy.Net.code (which is deprecated in K10 and unreliable). The only
    canonical identifier across both sides is the net name, so callers
    must pass `net_name` and we do all resolution by name.
    """

    def __init__(self, board):
        nets = list(board.get_nets())
        self._by_name: dict[str, object] = {
            (getattr(n, "name", "") or ""): n for n in nets
        }

    def resolve(self, net_name: Optional[str] = None, **_ignored):
        """Return a kipy Net object for the given net name, or None."""
        if not net_name:
            return None
        return self._by_name.get(net_name)


# --- Commit context ---------------------------------------------------------

#: What the last commit's new items and changes KiCad refused (`_Commit.push`):
#: [(kind, status code name, KiCad's message)], [] when it took them all.
LAST_REJECTIONS: list = []


def create_items_checked(board, items):
    """(created, rejected) for creating ITEMS on BOARD: what KiCad kept, and
    [(item, status code name, KiCad's message)] for each one it refused.

    kipy's Board.create_items unwraps EVERY per-item result of the
    CreateItems reply, refused or not, so a caller counting what it sent
    reported 688 tracks added on KiCad 11.0.0-rc1 where KiCad had refused 208
    of them. This sends the same CreateItems and reads each result's status.
    A board without kipy's client (a test stand-in) falls back to
    create_items and reports no rejection."""
    items = list(items)
    if not items:
        return [], []
    kicad, doc = getattr(board, '_kicad', None), getattr(board, '_doc', None)
    if kicad is None or doc is None or not hasattr(kicad, 'send'):
        return list(board.create_items(items) or []), []
    from kipy.board_types import unwrap
    from kipy.proto.common.commands.editor_commands_pb2 import (
        CreateItems, CreateItemsResponse, ItemStatusCode)
    from kipy.util import pack_any
    created, refused = [], []
    for some in _messages(items):
        cmd = CreateItems()
        cmd.header.document.CopyFrom(doc)
        cmd.items.extend([pack_any(i.proto) for i in some])
        results = list(kicad.send(cmd, CreateItemsResponse).created_items)
        created += [unwrap(r.item) for r in results if r.status.code == ItemStatusCode.ISC_OK]
        refused += _refused(some, results)
    return created, refused


def _messages(items) -> list:
    """ITEMS in lists of ITEMS_A_MESSAGE."""
    return [items[i:i + ITEMS_A_MESSAGE] for i in range(0, len(items), ITEMS_A_MESSAGE)]


def _refused(items, results) -> list:
    """[(item, status code name, KiCad's message)] of RESULTS, a reply's
    per-item results in the order of ITEMS, for each one that is not OK."""
    from kipy.proto.common.commands.editor_commands_pb2 import ItemStatusCode
    out = []
    for i, r in enumerate(results):
        if r.status.code != ItemStatusCode.ISC_OK:
            try:
                code = ItemStatusCode.Name(r.status.code)
            except ValueError:
                code = str(r.status.code)
            out.append((items[i] if i < len(items) else None, code,
                        r.status.error_message or ''))
    out += [(it, 'NO_RESULT', 'KiCad returned no result for it') for it in items[len(results):]]
    return out


def update_items_checked(board, items) -> list:
    """Send ITEMS, changed, back to BOARD; [(item, status code name, KiCad's
    message)] for each change KiCad did not carry out, which kipy's
    Board.update_items does not say.

    A PAD goes with its footprint named as the message's container. Sent like
    a track, KiCad 11 answers "Tried to create a pad in UNDEFINED, which is
    not a footprint" and leaves it as it was: the tracks of a net swap were
    laid and the pads under them kept their old nets. (Not by sending the
    footprint: 11.0.0-rc1 loses the angle of every text in one that is sent.)"""
    items = list(items)
    if not items:
        return []
    kicad, doc = getattr(board, '_kicad', None), getattr(board, '_doc', None)
    if kicad is None or doc is None or not hasattr(kicad, 'send'):
        board.update_items(items)
        return []
    from kipy.proto.common.commands.editor_commands_pb2 import (
        UpdateItems, UpdateItemsResponse)
    from kipy.util import pack_any
    groups = {'': [it for it in items if item_kind(it) != 'Pad']}
    pads = [it for it in items if item_kind(it) == 'Pad']
    for pad, parent in zip(pads, _pads_footprints(board, pads)):
        groups.setdefault(parent, []).append(pad)
    refused = []
    for parent, group in groups.items():
        for some in _messages(group):
            cmd = UpdateItems()
            cmd.header.document.CopyFrom(doc)
            cmd.header.container.value = parent
            cmd.items.extend([pack_any(i.proto) for i in some])
            refused += _refused(some, list(kicad.send(cmd, UpdateItemsResponse).updated_items))
    return refused


def _pads_footprints(board, pads) -> list:
    """The id of each pad's footprint: the pad's own word (KiCad 10.0.7 and
    kicad-python 0.9 on), else the footprint that lists it."""
    ids = [getattr(getattr(p.proto, 'parent', None), 'value', '') or '' for p in pads]
    if not all(ids):
        owner = {q.id.value: fp.id.value for fp in board.get_footprints() for q in fp.definition.pads}
        ids = [i or owner.get(p.id.value, '') for p, i in zip(pads, ids)]
    return ids


def item_kind(item) -> str:
    """'Track', 'Via', 'ArcTrack', 'Zone', ... of a kipy item ('?' for None)."""
    return type(item).__name__ if item is not None else '?'


def rejection_summary(rejected) -> dict:
    """The apply-result keys for a commit's rejections, new items and changes
    alike: `rejected` (count), `rejected_by_kind` ({kind: count}) and
    `rejected_reasons` ({"CODE: message": count}); every count 0 / {} when
    KiCad took everything."""
    by_kind, reasons = {}, {}
    for it, code, msg in rejected or ():
        k = item_kind(it)
        by_kind[k] = by_kind.get(k, 0) + 1
        r = f"{code}: {msg}" if msg else code
        reasons[r] = reasons.get(r, 0) + 1
    return {'rejected': len(rejected or ()), 'rejected_by_kind': by_kind,
            'rejected_reasons': reasons}


def rejection_line(summary) -> str:
    """One line naming a commit's rejections ('' when none), for a log and
    a tab's completion message."""
    n = (summary or {}).get('rejected') or 0
    if not n:
        return ''
    kinds = ', '.join(f"{c} {k}" for k, c in sorted(summary['rejected_by_kind'].items()))
    why = '; '.join(f"{r} (x{c})" for r, c in sorted(
        summary['rejected_reasons'].items(), key=lambda kv: -kv[1])[:3])
    return f"KiCad REFUSED {n} item(s) ({kinds}): {why}"


#: How many undo steps this plugin has put on the open board since it started.
_UNDO_STEPS = [0]


def undo_steps() -> int:
    """The number to hand to `undo_hint` once a step is applied."""
    return _UNDO_STEPS[0]


def undo_hint(since: int) -> str:
    """How the user takes back what went onto the board since `undo_steps()`
    was SINCE: a step may be several commits, and its refill is one more."""
    n = _UNDO_STEPS[0] - since
    return "Edit -> Undo" + (f" {n} times" if n > 1 else "")


class _Commit:
    """Builder that batches new items into a single push_commit call.

    After the push, `created` is what KiCad kept of the new items and
    `rejected` [(item, code, message)] what it refused (create_items_checked),
    `unchanged` the changes to its own items it did not carry out
    (update_items_checked); `rejections` the summary an apply result carries
    (rejection_summary). A refused change of a PAD's net fails the commit: the
    copper that goes with it would lie on the pad's old net."""

    def __init__(self, board, net_map: NetMap):
        self._board = board
        self._net_map = net_map
        self._live: dict = {}
        self._items: list = []
        self._updated: list = []        # (each item once: _queued)
        self._removed: list = []
        self._queued: dict = {'updated': set(), 'removed': set()}
        self.created: list = []
        self.rejected: list = []
        self.unchanged: list = []
        self.changed = False            # (something went to the board past push)
        self._handle = board.begin_commit()

    @property
    def rejections(self) -> dict:
        return rejection_summary(self.rejected + self.unchanged)

    def kept(self, kind: str, sent: int) -> int:
        """SENT new items of KIND less those KiCad refused."""
        return sent - sum(1 for it, _c, _m in self.rejected if item_kind(it) == kind)

    @property
    def board(self):
        return self._board

    @property
    def net_map(self) -> NetMap:
        return self._net_map

    def tracks(self) -> list:
        """The live board's tracks and arcs, read once a commit. An update
        sends the WHOLE item, so two passes that change one track (a swap its
        net, the finishing step its width) must change the same object, or
        the later sends the earlier's back; and a strip after them matches
        the tracks as they have left them, as on main's in-process board."""
        if 'tracks' not in self._live:
            self._live['tracks'] = list(self._board.get_tracks())
        return self._live['tracks']

    def vias(self) -> list:
        """The live board's vias, read once a commit (see tracks)."""
        if 'vias' not in self._live:
            self._live['vias'] = list(self._board.get_vias())
        return self._live['vias']

    def add(self, item) -> None:
        self._items.append(item)

    def extend(self, items: Iterable) -> None:
        self._items.extend(items)

    def update(self, item) -> None:
        """Queue a modification of an EXISTING board item."""
        if id(item) not in self._queued['updated']:
            self._queued['updated'].add(id(item))
            self._updated.append(item)

    def remove(self, item) -> None:
        """Queue deletion of an EXISTING board item (part of this undo step)."""
        if id(item) not in self._queued['removed']:
            self._queued['removed'].add(id(item))
            self._removed.append(item)

    def push(self, message: str) -> None:
        if self._removed:
            self._board.remove_items(self._removed)
        # (an item this commit removes takes no update: KiCad knows it no more)
        updated = [it for it in self._updated if id(it) not in self._queued['removed']]
        self.unchanged = update_items_checked(self._board, updated)
        pads = [r for r in self.unchanged if item_kind(r[0]) == 'Pad']
        if pads:
            raise RuntimeError(rejection_line(rejection_summary(pads)))
        if self._items:
            self.created, self.rejected = create_items_checked(
                self._board, self._items)
        LAST_REJECTIONS[:] = [(item_kind(it), c, m)
                              for it, c, m in self.rejected + self.unchanged]
        if LAST_REJECTIONS:
            print(f"WARNING ({message}): " + rejection_line(self.rejections)
                  + f" -- {len(self.created)} of {len(self._items)} new kept, "
                  f"{len(updated) - len(self.unchanged)} of {len(updated)} changes made",
                  flush=True)
        self._board.push_commit(self._handle, message)
        _UNDO_STEPS[0] += bool(self.changed or self._removed or updated or self._items)

    def drop(self) -> None:
        self._board.drop_commit(self._handle)


@contextmanager
def begin_commit(board, message: str = "KiCadRoutingTools"):
    """Context manager: yields a `_Commit` that aggregates new items.

    On clean exit, pushes everything as a single undo step. On exception --
    of the body, or of a push KiCad did not take -- drops the commit so the
    board state is unchanged. The whole commit is serialised against other
    IPC calls (see `ipc_lock`).
    """
    with ipc_lock():
        net_map = NetMap(board)
        commit = _Commit(board, net_map)
        try:
            yield commit
        except Exception:
            commit.drop()
            raise
        else:
            try:
                commit.push(message)
            except Exception:
                try:
                    commit.drop()
                except Exception:                                # noqa: BLE001
                    pass        # (KiCad is gone: nothing left to drop it in)
                raise


# --- Track / Via / Shape construction --------------------------------------

def track_mask(seg) -> dict:
    """make_track's mask keywords for a track made from SEG: its exposed
    copper and that opening's own margin (Segment.mask_exposed). {} for a
    track under the mask."""
    if not getattr(seg, "mask_exposed", False):
        return {}
    return {"mask_exposed": True, "mask_margin": getattr(seg, "mask_margin", None)}


def make_track(net_map: NetMap, start_x_mm: float, start_y_mm: float,
               end_x_mm: float, end_y_mm: float, width_mm: float,
               layer_name: str, net_name: Optional[str] = None,
               mask_exposed: bool = False, mask_margin: Optional[float] = None):
    """Build a kipy Track ready to be added to a commit.

    Net is assigned by name (the only stable identifier between PCBData's
    synthetic net_ids and kipy's Net objects). MASK_EXPOSED, MASK_MARGIN: a
    track with exposed copper and its opening's own margin in mm (`track_mask`),
    the writer's (layers "F.Cu" "F.Mask") (solder_mask_margin ..); KiCad takes
    them over the API from 10.0.7 on, kicad-python has them from 0.9.
    """
    t = _ensure_kipy().Track()
    t.start = vec_mm(start_x_mm, start_y_mm)
    t.end = vec_mm(end_x_mm, end_y_mm)
    t.width = _mm_to_nm(width_mm)
    t.layer = layer_id_for(layer_name)
    net = net_map.resolve(net_name=net_name)
    if net is not None:
        t.net = net
    elif net_name:
        print(f"Warning: net '{net_name}' not found on board; track will be netless")
    if mask_exposed:
        mask = getattr(t, "solder_mask", None)
        if hasattr(mask, "expose_copper"):
            mask.expose_copper = True
            mask.solder_mask_margin = (None if mask_margin is None
                                       else _mm_to_nm(mask_margin))
        else:
            print(f"Warning: a track with exposed copper on "
                  f"{net_name or 'no net'} is laid under the mask: this "
                  f"kicad-python has no such field (0.9 and later do)")
    return t


def flip_footprints(board, footprints, message: str) -> list:
    """Put each live footprint on the board's other side. Returns them as
    KiCad made them, in order, for their pose to be set on: those handed in
    keep their old pads and drawings (Board.flip_items: kicad-python 0.8 and
    KiCad 10.0.6 on). Raises where KiCad does not do it.

    Not by the footprint's own `layer`: KiCad 11 then calls the part a
    back-side one and leaves its pads, paste and drawings on the front, not
    mirrored. And in a commit of its own, an undo step before the poses':
    in one with them KiCad 11's Undo took the poses back and left the parts on
    the other side."""
    footprints = list(footprints)
    if not footprints:
        return []
    from kipy.board import BoardFlipDirection
    with begin_commit(board, message) as commit:
        done = board.flip_items(footprints, BoardFlipDirection.BFD_TOP_BOTTOM)
        if len(done) != len(footprints):
            raise RuntimeError(f"KiCad put {len(done)} of {len(footprints)} part(s) on the other side")
        commit.changed = True
    return done


def set_live_track_widths(commit, widths) -> int:
    """Give the live tracks and arc tracks named by uuid ({uuid: mm}) that
    width where they stand, as kicad_writer.set_track_widths does in a file:
    the IPC twin of main's gui_utils helper of this name. Returns the number
    of items changed, and says so when one is not there."""
    from kicad_parser import _kipy_uuid
    done = 0
    for t in commit.tracks():
        w = widths.get(_kipy_uuid(t))
        if w is not None:
            t.width = _mm_to_nm(w)
            commit.update(t)
            done += 1
    if done < len(widths):
        print(f"  WARNING: {len(widths) - done} of {len(widths)} track(s) to draw "
              f"wider are no longer on the board")
    return done


def set_via_free(via) -> bool:
    """Mark a kipy via free (#2067): KiCad's connectivity pass never re-nets it
    from the copper it touches. The engine sets it on a via whose only
    connection is its pour (stitching and fence vias, the GND return vias).
    KiCad takes the flag over the API from 10.0.7 on, kicad-python has it from
    0.9; False where this one has not, and the via is then created with its
    net and keeps it once the zones are refilled."""
    prop = getattr(type(via), "is_free", None)
    if not (isinstance(prop, property) and prop.fset is not None):
        return False
    via.is_free = True
    return True


def apply_teardrops(board) -> tuple:
    """Teardrops enabled on every pad and via of the live board (#489 section
    9), for the tabs' "Add teardrops" box: the IPC twin of main's
    gui_utils.apply_teardrops_to_board, and what the file writers do with
    --add-teardrops. Its own undo step. Returns (pads, vias) changed.

    KiCad takes the setting over the API from 10.0.7 on, kicad-python has it
    from 0.9; where one of them does not know it, that is said and the board
    left as it is. Never raises: the step's copper is on the board already."""
    try:
        from kipy.board_types import PadTeardropMode
        on = PadTeardropMode.PTM_ENABLED
        with begin_commit(board, "KiCadRoutingTools: teardrops") as commit:
            pads, vias = ([it for it in items if it.teardrop.mode != on]
                          for items in (list(board.get_pads()), commit.vias()))
            for it in pads + vias:
                it.teardrop.mode = on
                commit.update(it)
        first = next((v for v in board.get_vias() if vias and v.id == vias[0].id), None)
        if first is not None and first.teardrop.mode != on:
            raise RuntimeError("this KiCad does not take the setting over its API (10.0.7 and later do)")
    except Exception as e:                                       # noqa: BLE001
        print(f"(teardrops not set: {e}; the command line's --add-teardrops writes them)")
        return 0, 0
    if pads or vias:
        print(f"Teardrops enabled on {len(pads)} pad(s) and {len(vias)} via(s)")
    return len(pads), len(vias)


def set_item_locked(item, locked: bool) -> None:
    """Set a kipy item's KiCad lock (#521 / #1054): a footprint, track, arc
    or via -- the write half of kicad_parser.kipy_locked.

    kicad-python 0.7.1 wraps `locked` as a property on all four (probed);
    kipy_locked's note records an earlier release without it on Track /
    ArcTrack, where an assignment would set a Python attribute KiCad never
    sees. So write the property where the class has one, the proto (which
    carries the field on every item) otherwise."""
    cls_prop = getattr(type(item), "locked", None)
    if isinstance(cls_prop, property) and cls_prop.fset is not None:
        item.locked = bool(locked)
        return
    try:
        from kipy.proto.common.types import LockedState
        item.proto.locked = (LockedState.LS_LOCKED if locked
                             else LockedState.LS_UNLOCKED)
    except Exception:                                            # noqa: BLE001
        pass


def kipy_via_type_value(via_type):
    """The kipy ViaType for a Via.via_type, or None for a through via (a new
    kipy Via is already VT_THROUGH). The IPC twin of main's
    kicad_parser.pcbnew_viatype_value: KiCad 10 has VT_BLIND and VT_BURIED,
    an older kicad-python one VT_BLIND_BURIED for both."""
    try:
        from kipy.proto.board.board_types_pb2 import ViaType
    except Exception:                                            # noqa: BLE001
        return None
    if via_type == 'micro':
        return getattr(ViaType, 'VT_MICRO', None)
    if via_type in ('blind', 'buried'):
        own = getattr(ViaType, 'VT_BURIED' if via_type == 'buried'
                      else 'VT_BLIND', None)
        return own if own is not None else getattr(ViaType, 'VT_BLIND_BURIED', None)
    return None


def make_via(net_map: NetMap, x_mm: float, y_mm: float, size_mm: float,
             drill_mm: float, top_layer: str = "F.Cu",
             bottom_layer: str = "B.Cu", net_name: Optional[str] = None,
             tenting_attrs: Optional[dict] = None, via_type=None,
             free: bool = False):
    """Build a kipy Via ready to be added to a commit.

    `via_type` is the Via's own Via.via_type ('through' / 'blind' / 'buried'
    / 'micro', #1268). It DECIDES the span, as KiCad does and as
    kicad_writer.generate_via_sexpr does for the file: only a blind, buried
    or micro via spans part of the stack, and None or 'through' (every via
    the tool adds) is a through via whatever pair it names -- a new kipy Via
    is VT_THROUGH, whose drill kipy holds at F.Cu/B.Cu. (Unlike pcbnew's
    PCB_VIA, where main's gui_utils.set_via_layers must set the type before
    the pair, kipy's setter resets the drill only for a THROUGH type, so the
    order is immaterial here.) Without it every apply re-created an existing
    blind or micro via as a through via.

    `tenting_attrs` is the via's protection spec (#489 s8 / #741 / #962), the
    same `{token: raw inner s-expr}` the parsers produce: an input via's own
    spec when this re-places it, or #962's Type VII stamp. It is written onto
    the padstack (`kicad_parser.kipy_set_via_protection`); empty or None
    writes nothing, so the via inherits the board's `(setup ...)` -- what
    pcbnew does for a via the GUI adds.

    `free` is the via's own flag (#2067: stitch, fence and GND return vias,
    which the file writer and main's pcbnew front mark free so KiCad never
    re-nets them from a stale fill): `set_via_free`.
    """
    v = _ensure_kipy().Via()
    v.position = vec_mm(x_mm, y_mm)
    # kipy 0.7 has set_diameter/set_drill_diameter setters; older releases
    # exposed the same fields as attributes. Use the setter when present.
    if hasattr(v, "set_diameter"):
        v.set_diameter(_mm_to_nm(size_mm))
    else:
        v.diameter = _mm_to_nm(size_mm)
    if hasattr(v, "set_drill_diameter"):
        v.set_drill_diameter(_mm_to_nm(drill_mm))
    else:
        v.drill_diameter = _mm_to_nm(drill_mm)
    net = net_map.resolve(net_name=net_name)
    if net is not None:
        v.net = net
    elif net_name:
        print(f"Warning: net '{net_name}' not found on board; via will be netless")
    # Blind/buried/micro: kipy stores the span on padstack.drill, not on the
    # Via wrapper.
    vt = kipy_via_type_value(via_type)
    if vt is not None:
        try:
            v.type = vt
            drill = v.padstack.drill
            drill.start_layer = layer_id_for(top_layer)
            drill.end_layer = layer_id_for(bottom_layer)
        except Exception as e:                                   # noqa: BLE001
            print(f"Warning: {via_type} via ({top_layer}->{bottom_layer}) "
                  f"not supported on this kipy version ({e}); "
                  f"falling back to through via")
    if tenting_attrs:
        from kicad_parser import kipy_set_via_protection
        # What cannot be written is reported by disclose_unwritten_via_protection,
        # which the apply paths call once per commit rather than once per via.
        kipy_set_via_protection(v, tenting_attrs)
    if free:
        set_via_free(v)
    return v


def _via_spec(via) -> dict:
    """The protection spec (`tenting_attrs`) a via carries, engine dict or
    kicad_parser.Via alike; {} when it carries none."""
    spec = (via.get('tenting_attrs') if isinstance(via, dict)
            else getattr(via, 'tenting_attrs', None))
    return dict(spec or {})


def disclose_unwritten_via_protection(vias, net_name_for, pcb_data,
                                      context: str) -> int:
    """Say which of `vias` this front laid WITHOUT part of the protection
    they carry. Returns the number of vias reported.

    `make_via` writes a via's spec onto its padstack -- a re-placed via's own
    (#489 s8, #741) or #962's IPC-4761 Type VII stamp -- through
    `kicad_parser.kipy_set_via_protection`. What that cannot write (every
    token, on a kicad-python older than 0.7; a token or value it does not
    know) the via INHERITS from the board's `(setup ...)` instead, which is a
    silent fab change unless it is said. The tokens are found by writing each
    spec onto a throwaway Via, so this can never disagree with the writer.

    A lost part that FABRICATES the same as inheriting (it restates the
    board's own setup) is not reported: dropping it changes nothing. Accepts
    engine dicts and kicad_parser.Via objects.
    """
    from fab_notes import effective_via_protection, is_filled_and_capped
    from kicad_parser import kipy_set_via_protection
    setup = getattr(getattr(pcb_data, 'board_info', None),
                    'via_protection_setup', None) or {}
    inherited = effective_via_protection({}, setup)
    lost = []
    for v in vias or ():
        spec = _via_spec(v)
        if not spec:
            continue
        try:
            unwritten = kipy_set_via_protection(_ensure_kipy().Via(), spec)
        except Exception:                                        # noqa: BLE001
            unwritten = sorted(spec)
        if not unwritten:
            continue
        dropped = {t: spec[t] for t in unwritten}
        if effective_via_protection(dropped, setup) == inherited:
            continue
        get = v.get if isinstance(v, dict) else (lambda k, _v=v: getattr(_v, k, None))
        lost.append((get('x'), get('y'), net_name_for(get('net_id')),
                     unwritten,
                     is_filled_and_capped(effective_via_protection(spec, setup))))
    if not lost:
        return 0
    n_vii = sum(1 for e in lost if e[4])
    print(f"  WARNING ({context}): {len(lost)} via(s) carry protection this "
          f"front could not write, so those tokens INHERIT the board's "
          f"(setup ...) instead (#489 s8 / #741 / #962). kicad-python 0.7+ "
          f"writes all five.")
    if n_vii:
        print(f"    {n_vii} of them declare IPC-4761 Type VII (filled + "
              f"capped), which a via in a pad or paste opening needs: declare "
              f"it on each via in KiCad's via properties, or on the fab "
              f"drawing.")
    for x, y, net, toks, _vii in lost[:6]:
        where = (f"({x:.3f}, {y:.3f})" if x is not None and y is not None
                 else "(?)")
        print(f"    {where} on {net or 'no net'}: {'/'.join(toks)}")
    if len(lost) > 6:
        print(f"    ... and {len(lost) - 6} more")
    return len(lost)


def make_debug_line(start_xy: tuple[float, float], end_xy: tuple[float, float],
                    layer_name: str, width_mm: float = 0.05):
    """Build a kipy BoardShape segment for debug visualisation on a User layer."""
    s = _ensure_kipy().BoardShape()
    # BoardShape.shape_type / .stroke_width vary between kipy releases.
    # Probe defensively; missing attrs are silently ignored.
    try:
        from kipy.board_types import BoardShapeType
        s.shape_type = BoardShapeType.SEGMENT
    except (ImportError, AttributeError):
        pass
    s.start = vec_mm(*start_xy)
    s.end = vec_mm(*end_xy)
    s.layer = layer_id_for(layer_name)
    if hasattr(s, "stroke_width"):
        s.stroke_width = _mm_to_nm(width_mm)
    else:
        s.width = _mm_to_nm(width_mm)
    return s


# --- Zone construction -----------------------------------------------------

def make_zone(net_map: NetMap, polygon_mm, layer_name: str,
              net_name: Optional[str] = None,
              clearance_mm: float = 0.2,
              min_thickness_mm: float = 0.1,
              priority: int = 0,
              thermal_relief: bool = False,
              holes=()):
    """Build a kipy Zone (copper fill) ready to be added to a commit.

    polygon_mm: iterable of (x_mm, y_mm) outline points. Must form a
        closed loop (last point auto-connects to first).
    holes: rings of (x_mm, y_mm) points the pour leaves out, the zone dict's
        own `holes` (a pour on an outer layer keeps out of the pads' openings
        in the solder mask).

    `priority` and `thermal_relief` are the zone dict's own (route_planes
    puts both in every pour it returns), written as the CLI writer writes
    them (kicad_writer.generate_zone_sexpr) and main's SWIG applier sets them:
    overlapping pours MUST differ in priority, or KiCad has no defined winner
    and tie-breaks on the zones' ids, so the fill moves between runs
    (kicad_writer.zone_overlap_priorities); pads connect solid unless the run
    asked for thermal relief, and the spokes are the writer's 0.2 mm gap and
    width, not KiCad's 0.5 mm defaults.
    """
    Zone, ZoneType, PolyLine, PolyLineNode, PolygonWithHoles = _zone_types()

    # from_xy (nanometres) on EVERY kipy, not the 0.7+ from_xy_mm convenience:
    # that one truncates, exactly as Vector2.from_xy_mm does -- see vec_mm for
    # the measurement. from_xy is the older of the two, so it is always there.
    def ring(points):
        polyline = PolyLine()
        for x_mm, y_mm in points:
            polyline.append(PolyLineNode.from_xy(_mm_to_nm(x_mm), _mm_to_nm(y_mm)))
        return polyline

    poly_with_holes = PolygonWithHoles()
    poly_with_holes.outline = ring(polygon_mm)
    for hole in holes or ():
        poly_with_holes.proto.holes.append(ring(hole).proto)

    zone = Zone()
    zone.type = ZoneType.ZT_COPPER
    zone.outline = poly_with_holes
    zone.layers = [layer_id_for(layer_name)]
    zone.clearance = _mm_to_nm(clearance_mm)
    zone.min_thickness = _mm_to_nm(min_thickness_mm)
    if priority:
        zone.priority = int(priority)
    try:
        from kipy.proto.board.board_types_pb2 import ZoneConnectionStyle
        conn = zone.connection
        conn.zone_connection = (ZoneConnectionStyle.ZCS_THERMAL if thermal_relief
                                else ZoneConnectionStyle.ZCS_FULL)
        # On the proto: kicad-python 0.7.1's `thermal_spokes` property wraps
        # a COPY (ThermalSpokeSettings(proto=...)), so a set through it is lost.
        spokes = zone.proto.copper_settings.connection.thermal_spokes
        spokes.gap.value_nm = _mm_to_nm(0.2)
        spokes.width.value_nm = _mm_to_nm(0.2)
    except Exception as e:                                       # noqa: BLE001
        print(f"Warning: zone pad connection not set on this kipy ({e}); "
              f"KiCad's default applies")

    if net_name:
        net = net_map.resolve(net_name=net_name)
        if net is not None:
            zone.net = net
        else:
            print(f"Warning: net '{net_name}' not found; zone will be netless")
    return zone


def make_keepout_zone(polygon_mm, layer_names, name: str = ""):
    """Build a copper-pour keep-out RULE AREA (#448's NPTH-slot keep-out) --
    the CLI's kicad_writer.generate_keepout_zone_sexpr: pours kept out,
    tracks, vias, pads and footprints allowed."""
    Zone, ZoneType, PolyLine, PolyLineNode, PolygonWithHoles = _zone_types()
    polyline = PolyLine()
    for x_mm, y_mm in polygon_mm:
        polyline.append(PolyLineNode.from_xy(_mm_to_nm(x_mm), _mm_to_nm(y_mm)))
    poly_with_holes = PolygonWithHoles()
    poly_with_holes.outline = polyline
    zone = Zone()
    zone.type = ZoneType.ZT_RULE_AREA
    zone.outline = poly_with_holes
    zone.layers = [layer_id_for(n) for n in layer_names]
    if name:
        zone.name = name
    ra = zone.proto.rule_area_settings
    ra.keepout_copper = True
    ra.keepout_tracks = False
    ra.keepout_vias = False
    ra.keepout_pads = False
    ra.keepout_footprints = False
    return zone


def _is_pour(zone) -> bool:
    """A copper POUR: not a rule area and not a teardrop (#1164, which pcbnew
    and kipy both carry as a zone). A zone without a `type` (an older kipy,
    or a test stand-in) is taken as a pour, as it always was."""
    zt = getattr(zone, "type", None)
    if zt is None:
        return True
    # The zone type and the teardrop settings each on their own: kicad-python
    # 0.9 renamed the teardrop enum (TeardropType -> ZoneTeardropType), and
    # the two imported together failed together, so EVERY zone -- rule
    # areas included -- read as a pour.
    try:
        from kipy.proto.board.board_types_pb2 import ZoneType
    except Exception:                                            # noqa: BLE001
        ZoneType = None
    if ZoneType is not None and zt in (
            getattr(ZoneType, "ZT_RULE_AREA", object()),
            getattr(ZoneType, "ZT_TEARDROP", object()),
            getattr(ZoneType, "ZT_GRAPHICAL", object())):
        return False
    try:
        if zone.is_rule_area():
            return False
    except Exception:                                            # noqa: BLE001
        pass
    # A teardrop can also come as a copper zone carrying teardrop settings --
    # the form kicad_parser's kipy zone read flags (_kipy_zone_entries).
    try:
        from kicad_parser import kipy_teardrop_kind
        if kipy_teardrop_kind(zone.teardrop) in ('VIA_PAD', 'TRACK_END'):
            return False
    except Exception:                                            # noqa: BLE001
        pass
    return True


def refill_pours(board, wait_s: float = 1800.0) -> int:
    """KiCad's own "Fill All Zones" on the live board, waited for. Returns the
    number of pours (0: none, or KiCad could not be asked, which is said).

    The IPC twin of main's gui_utils.refill_all_zones, for the end of a step's
    apply: KiCad fills nothing on a commit unless its user has ticked
    "Automatically refill zones", which is off as KiCad ships (10 and 11). A
    new pour stood there as an empty outline, and new copper on the old fill,
    until somebody pressed B. The fill is an undo step of its own.

    Its own wait, not kipy's `block=True`: that one catches the wrong
    exception, so a fill longer than the client's timeout raised, and it never
    counts its polls."""
    try:
        with ipc_lock():
            pours = sum(1 for z in board.get_zones() if _is_pour(z))
            if not pours:
                return 0
            board.refill_zones(block=False)
            _wait_until_answered(wait_s)
            _UNDO_STEPS[0] += 1
        return pours
    except Exception as e:                                       # noqa: BLE001
        print(f"(zones not refilled: {e}; press B in KiCad to refill them)")
        return 0


def _wait_until_answered(wait_s: float) -> None:
    """KiCad does the fill in its own event loop: until it is through it does
    not answer, or answers that it is busy."""
    import time
    from kipy.errors import ApiError, ConnectionError as NoAnswer
    from kipy.proto.common import ApiStatusCode
    kicad, end = connect(), time.monotonic() + wait_s
    while True:
        time.sleep(0.1)
        try:
            kicad.get_version()
            return
        except ApiError as e:
            if e.code != ApiStatusCode.AS_BUSY or time.monotonic() > end:
                raise
        except NoAnswer as e:
            # (sent, and no answer in time: still filling; not sent: it is gone)
            if 'receiving' not in str(e) or time.monotonic() > end:
                raise


def _live_pours(board, replaced_keys=()):
    """(pour keys, replaceable, zone names) of the board's zones.

    pour keys: {(net_name, layer_name)} of the SINGLE-layer pours -- the
    duplicate guard's set. A multi-layer pour is never a duplicate of a
    single-layer one: route_planes pours the new zone BESIDE it at a higher
    priority and plane_io never deletes it to replace one layer, so counting
    its layers here skipped a pour the CLI makes (main's SWIG guard keys only
    such a zone's first layer, GetLayer(), and diverges there instead).
    replaceable: {(net_name, layer_name): [zone]}, the pours this run's
    `replace_existing` zones supersede -- `replaced_keys`, their (net, layer)
    pairs. A pour goes only when EVERY copper layer it covers is replaced
    (#1299, plane_io's rule): a multi-layer pour the run pours on all of its
    layers is listed under each of them, one it pours on some is kept. zone
    names: every zone's name, rule areas included, so a re-run never
    duplicates #448's keep-outs."""
    keys: set[tuple[str, str]] = set()
    replaceable: dict = {}
    names: set = set()
    replaced_keys = set(replaced_keys or ())
    try:
        with ipc_lock():
            zones = list(board.get_zones())
    except Exception:                                            # noqa: BLE001
        return keys, replaceable, names
    for z in zones:
        zname = getattr(z, "name", "") or ""
        if zname:
            names.add(zname)
        if not _is_pour(z):
            continue
        net_name = ""
        net = getattr(z, "net", None)
        if net is not None:
            net_name = getattr(net, "name", "") or ""
        # Copper layers only, as the parsers read a zone's span.
        span = [n for n in (layer_name_for(bl)
                            for bl in (getattr(z, "layers", None) or []))
                if n and n.endswith(".Cu")]
        if len(span) == 1:
            keys.add((net_name, span[0]))
        if span and all((net_name, l) in replaced_keys for l in span):
            for l in span:
                replaceable.setdefault((net_name, l), []).append(z)
    return keys, replaceable, names


def existing_zone_keys(board) -> set[tuple[str, str]]:
    """Return the {(net_name, layer_name)} pairs the board already pours with a
    single-layer pour (see _live_pours).

    Used by the planes tab to skip duplicate zone creation when running the
    plane builder more than once. Teardrops and rule areas are not pours
    (#1164) and do not count.
    """
    return _live_pours(board)[0]


# --- Apply routing results --------------------------------------------------


# --- Pad / stub net swaps and layer modifications ---------------------------
#
# write_routed_output applies polarity pad swaps, target swaps, and stub
# layer modifications to the output FILE; in plugin mode the same changes
# must be applied to the live board, or the new tracks land beside pads
# that still carry the old nets (shorts at swapped pads). This mirrors the
# file writer's order of operations: target swaps -> layer mods -> polarity
# swaps, all queued on the shared commit via update_items.

def _apply_board_swaps(commit: _Commit, board, results_data: dict, pcb_data) -> int:
    """Apply swap/modification info from a routing payload to the live board.

    Returns the number of modified items (pads, tracks, vias).
    """
    from routing_utils import pos_key

    pad_swaps = results_data.get("pad_swaps") or []
    target_swaps = results_data.get("target_swap_info") or []
    se_swaps = results_data.get("single_ended_target_swap_info") or []
    seg_mods = results_data.get("all_segment_modifications") or []
    if not (pad_swaps or target_swaps or se_swaps or seg_mods):
        return 0

    def net_name_for(net_id):
        net = pcb_data.nets.get(net_id) if pcb_data else None
        return net.name if net is not None else None

    tracks = commit.tracks()
    vias = commit.vias()
    pads = list(board.get_pads())

    def item_net_name(item):
        return (getattr(item.net, "name", "") or "") if item.net is not None else ""

    def set_net(item, net_name):
        net = commit.net_map.resolve(net_name)
        if net is not None:
            item.net = net
            commit.update(item)

    def collect_at(positions, old_net_id, layer_name=None):
        """Tracks/vias of the old net with an endpoint at one of the positions."""
        old_name = net_name_for(old_net_id)
        if not positions or old_name is None:
            return []
        keys = {pos_key(x, y) for x, y in positions}
        layer_id = layer_id_for(layer_name) if layer_name else None
        found = []
        for t in tracks:
            if item_net_name(t) != old_name:
                continue
            if layer_id is not None and t.layer != layer_id:
                continue
            sx, sy = _vec_xy_mm(t.start)
            ex, ey = _vec_xy_mm(t.end)
            if pos_key(sx, sy) in keys or pos_key(ex, ey) in keys:
                found.append(t)
        for v in vias:
            if item_net_name(v) != old_name:
                continue
            vx, vy = _vec_xy_mm(v.position)
            if pos_key(vx, vy) in keys:
                found.append(v)
        return found

    def find_board_pad(pad_obj):
        """Locate the kipy pad matching a kicad_parser Pad (position + number)."""
        for p in pads:
            px, py = _vec_xy_mm(p.position)
            if (abs(px - pad_obj.global_x) < 0.01 and
                    abs(py - pad_obj.global_y) < 0.01 and
                    str(p.number) == str(pad_obj.pad_number)):
                return p
        return None

    modified = 0

    def swap_pad_pair(pad_a, pad_b, label):
        nonlocal modified
        ka = find_board_pad(pad_a)
        kb = find_board_pad(pad_b)
        if ka is None or kb is None:
            print(f"  WARNING: could not find {label} pads to swap: "
                  f"{pad_a.component_ref}:{pad_a.pad_number} <-> "
                  f"{pad_b.component_ref}:{pad_b.pad_number}")
            return
        ka.net, kb.net = kb.net, ka.net
        commit.update(ka)
        commit.update(kb)
        modified += 2

    # 1. Diff pair target swaps (collect all moves first so the two swap
    #    directions cannot double-swap an item)
    for swap in target_swaps:
        moves = []
        for positions, old_id, new_id, layer in (
                (swap["p1_p_positions"], swap["p1_p_net_id"], swap["p2_p_net_id"], swap.get("p1_layer")),
                (swap["p1_n_positions"], swap["p1_n_net_id"], swap["p2_n_net_id"], swap.get("p1_layer")),
                (swap["p2_p_positions"], swap["p2_p_net_id"], swap["p1_p_net_id"], swap.get("p2_layer")),
                (swap["p2_n_positions"], swap["p2_n_net_id"], swap["p1_n_net_id"], swap.get("p2_layer"))):
            new_name = net_name_for(new_id)
            for item in collect_at(positions, old_id, layer):
                moves.append((item, new_name))
        for item, new_name in moves:
            set_net(item, new_name)
        modified += len(moves)
        if swap.get("p1_p_pad") and swap.get("p2_p_pad"):
            swap_pad_pair(swap["p1_p_pad"], swap["p2_p_pad"], "target-swap P")
        if swap.get("p1_n_pad") and swap.get("p2_n_pad"):
            swap_pad_pair(swap["p1_n_pad"], swap["p2_n_pad"], "target-swap N")

    # 2. Single-ended target swaps
    for swap in se_swaps:
        moves = []
        for positions, old_id, new_id in (
                (swap["n1_positions"], swap["n1_net_id"], swap["n2_net_id"]),
                (swap["n2_positions"], swap["n2_net_id"], swap["n1_net_id"])):
            new_name = net_name_for(new_id)
            for item in collect_at(positions, old_id):
                moves.append((item, new_name))
        for item, new_name in moves:
            set_net(item, new_name)
        modified += len(moves)
        if swap.get("n1_pad") and swap.get("n2_pad"):
            swap_pad_pair(swap["n1_pad"], swap["n2_pad"], "target-swap")

    # 3. Stub layer modifications (prefer net-matched, fall back to
    #    coordinates only - net IDs may have changed due to swaps)
    for mod in seg_mods:
        start_key = pos_key(mod["start"][0], mod["start"][1])
        end_key = pos_key(mod["end"][0], mod["end"][1])
        net_name = net_name_for(mod["net_id"])
        old_layer_id = layer_id_for(mod["old_layer"]) if mod.get("old_layer") else None
        new_layer_id = layer_id_for(mod["new_layer"])

        def matches(t, require_net):
            if require_net and item_net_name(t) != net_name:
                return False
            if old_layer_id is not None and t.layer != old_layer_id:
                return False
            s = pos_key(*_vec_xy_mm(t.start))
            e = pos_key(*_vec_xy_mm(t.end))
            return (s, e) == (start_key, end_key) or (s, e) == (end_key, start_key)

        target = next((t for t in tracks if matches(t, True)), None)
        if target is None:
            target = next((t for t in tracks if matches(t, False)), None)
        if target is not None and new_layer_id is not None:
            target.layer = new_layer_id
            # A move under a per-layer width rule re-widths the copper
            # (#2084), as kicad_writer.modify_segment_layers rewrites the
            # file's width. Mods apply in order, so a chain ends at its last
            # re-width, the writer's rule.
            if 'new_width' in mod:
                target.width = _mm_to_nm(mod['new_width'])
            commit.update(target)
            modified += 1

    # 4. Polarity fix pad swaps + their stub chains
    for swap in pad_swaps:
        swap_pad_pair(swap["pad_p"], swap["pad_n"], "polarity")
        moves = []
        for positions, old_id, new_id in (
                (swap.get("p_stub_positions"), swap["p_net_id"], swap["n_net_id"]),
                (swap.get("n_stub_positions"), swap["n_net_id"], swap["p_net_id"])):
            new_name = net_name_for(new_id)
            for item in collect_at(positions, old_id):
                moves.append((item, new_name))
        for item, new_name in moves:
            set_net(item, new_name)
        modified += len(moves)

    return modified


def _report_unmatched_strip(kind, leftovers, limit=6):
    """Say which flagged copper this apply could NOT find on the live board.

    The CLI writer has always had this channel (`unmatched_out=` on
    `remove_segments_from_content` / `remove_vias_from_content`); the IPC apply
    matched silently and dropped the misses on the floor. That silence is not
    cosmetic: a strip that matches NOTHING leaves the old copper in place while
    the replacement is added on top, so the board ships stacked same-net
    barrels and foreign copper running into a via the engine believed was
    gone -- and every count the apply returns still looks healthy.

    Measured on rp2350_fpga_eensy_prePlane: the engine reported "Stripping 7
    stale input via(s)", this apply matched ZERO of them, and the live board
    came out with 8 vias the CLI chain does not have and 9 DRC violations the
    CLI chain does not have. Nothing in the run said so.
    """
    if not leftovers:
        return
    print(f"  WARNING: {len(leftovers)} flagged {kind}(s) could not be matched "
          f"on the live board and were NOT removed; the copper that replaces "
          f"them is being added on top")
    for item in leftovers[:limit]:
        if kind == "via":
            print(f"    via at ({item.x:.3f}, {item.y:.3f}) net_id={item.net_id}")
        else:
            print(f"    segment ({item.start_x:.3f}, {item.start_y:.3f}) -> "
                  f"({item.end_x:.3f}, {item.end_y:.3f}) on {item.layer} "
                  f"net_id={item.net_id}")
    if len(leftovers) > limit:
        print(f"    ... {len(leftovers) - limit} more")


def strip_listed_tracks(commit, board, segments, net_name_for):
    """Remove the live board's tracks a strip list names, as the CLI writer's
    strip does (kicad_writer.match_stack_members, #1556): matched by span,
    layer, net and lock, COUNTED, and the listed width first. A set of
    endpoint keys removed EVERY member of a same-span stack, the keeper too,
    and some sites matched across layers. The lock is in the key as in
    remove_segments_from_content: an unlocked target never takes the locked
    original stacked under it. The IPC twin of main's
    gui_utils.remove_listed_segments, for every strip site in this adapter.

    Arc tracks are not candidates (a strip list names straight segments), as
    on main. Returns ``(removed, [listed segments left unmatched])``."""
    if not segments:
        return 0, []
    from routing_utils import pos_key
    from kicad_writer import match_stack_members
    from kicad_parser import kipy_locked

    def _span(a, b, layer, net, locked):
        return (frozenset((a, b)), layer, net, bool(locked))
    targets = [(_span(pos_key(s.start_x, s.start_y), pos_key(s.end_x, s.end_y),
                      layer_id_for(s.layer), net_name_for(s.net_id),
                      getattr(s, 'locked', False)), s.width)
               for s in segments]
    tracks = [t for t in commit.tracks() if type(t).__name__ != "ArcTrack"]
    items = []
    for t in tracks:
        sx, sy = _vec_xy_mm(t.start)
        ex, ey = _vec_xy_mm(t.end)
        tname = (getattr(t.net, "name", "") or "") if t.net is not None else ""
        items.append((_span(pos_key(sx, sy), pos_key(ex, ey), t.layer, tname,
                            kipy_locked(t)),
                      _nm_to_mm(getattr(t, "width", 0))))
    gone, unmatched = match_stack_members(targets, items)
    for i in sorted(gone):
        commit.remove(tracks[i])
    return len(gone), [segments[i] for i in unmatched]


def apply_routing_results(board, results_data: dict, *,
                          pcb_data=None,
                          add_debug_lines: bool = False,
                          message: str = "KiCadRoutingTools: route") -> dict:
    """Apply a routing-result payload to the live board in one commit.

    `pcb_data` is required to translate the synthetic net_ids that segments
    and vias carry into the canonical net names that kipy uses to assign
    `track.net` / `via.net`. Without it every track ends up netless.

    Returns a dict with counts: {"tracks": N, "vias": N, "debug_lines": N,
    "swapped_items": N} - the latter counts existing pads/tracks/vias whose
    nets or layers were modified by polarity/target swaps and stub layer
    switching.
    """
    counts = {"tracks": 0, "vias": 0, "debug_lines": 0, "swapped_items": 0,
              "removed": 0}

    def net_name_for(net_id):
        if pcb_data is None or net_id is None:
            return None
        net = pcb_data.nets.get(net_id)
        return net.name if net is not None else None

    from routing_utils import pos_key

    with begin_commit(board, message) as commit:
        # Pad/stub net swaps (polarity fixes, target swaps) and stub layer
        # modifications first - the new tracks were routed assuming them
        counts["swapped_items"] = _apply_board_swaps(commit, board, results_data, pcb_data)

        # A track that takes another width where it lies (route.py
        # _ship_widths), before anything is matched by width: the live item
        # stays, with its uuid, group, arc and solder-mask opening.
        if results_data.get("track_widths"):
            counts["widened"] = set_live_track_widths(
                commit, results_data["track_widths"])

        # Remove original-board dead-end copper the post-route sweep flagged
        # (issue #84), mirroring the CLI writer's strip so GUI output matches.
        # Match each flagged segment to a live track by unordered endpoint pair,
        # layer, and net, then delete it as part of this commit.
        segs_to_remove = results_data.get("segments_to_remove") or []
        if segs_to_remove:
            # Counted and width-preferring, as the CLI writer's strip (#1556).
            _n, _left = strip_listed_tracks(commit, board, segs_to_remove,
                                            net_name_for)
            counts["removed"] += _n
            counts["segments_unmatched"] = len(_left)
            _report_unmatched_strip("segment", _left)

        # Remove original-board VIAS the pipeline flagged (#508 finding 11:
        # route_diff returns vias_to_remove alongside segments_to_remove).
        # Without this the IPC apply strips the flagged TRACKS but leaves their
        # vias behind, so a ripped-up route keeps stale barrels on the board.
        vias_to_remove = results_data.get("vias_to_remove") or []
        if vias_to_remove:
            # Counted and lock-keyed, as remove_vias_from_content: one live
            # via per listing, and an unlocked listing never takes the locked
            # original at its position (main's gui_utils.remove_listed_vias).
            from kicad_parser import kipy_locked
            want = {}
            for v in vias_to_remove:
                k = (pos_key(v.x, v.y), net_name_for(v.net_id),
                     bool(getattr(v, "locked", False)))
                want.setdefault(k, []).append(v)
            for vv in commit.vias():
                vx, vy = _vec_xy_mm(vv.position)
                vname = ((getattr(vv.net, "name", "") or "")
                         if vv.net is not None else "")
                k = (pos_key(vx, vy), vname, kipy_locked(vv))
                if want.get(k):
                    want[k].pop()
                    commit.remove(vv)
                    counts["removed"] += 1
            _left = [v for vs in want.values() for v in vs]
            counts["vias_unmatched"] = len(_left)
            _report_unmatched_strip("via", _left)

        # Segments + vias from each net's result
        for result in results_data.get("results", []):
            for seg in result.get("new_segments", []):
                commit.add(make_track(
                    commit.net_map,
                    seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                    seg.width, seg.layer,
                    net_name=net_name_for(seg.net_id), **track_mask(seg),
                ))
                counts["tracks"] += 1
            for via in result.get("new_vias", []):
                commit.add(_via_from_obj(commit.net_map, via, net_name_for))
                counts["vias"] += 1
        # Vias added by inter-layer swap optimisation
        for via in results_data.get("all_swap_vias", []):
            commit.add(_via_from_obj(commit.net_map, via, net_name_for))
            counts["vias"] += 1
        # Reuse-connector segments from inter-layer swapping (#340 / #508
        # finding 9): when a swap anchors its transition on an EXISTING same-net
        # via instead of placing a new one, the pad->via connector copper rides
        # the all_swap_segments channel rather than a result's new_segments.
        # Dropping it leaves the swapped net floating -- DRC-clean but OPEN,
        # which connectivity checks catch and DRC never does.
        for seg in results_data.get("all_swap_segments", []):
            commit.add(make_track(
                commit.net_map,
                seg.start_x, seg.start_y, seg.end_x, seg.end_y,
                seg.width, seg.layer,
                net_name=net_name_for(seg.net_id),
            ))
            counts["tracks"] += 1
        # Optional debug lines on User layers
        if add_debug_lines:
            counts["debug_lines"] = _add_debug_lines(commit, results_data)
    # What KiCad KEPT: an item it refused is not "added" (kipy's create_items
    # hides the refusals; the commit reads them, create_items_checked).
    counts["tracks"] = commit.kept("Track", counts["tracks"])
    counts["vias"] = commit.kept("Via", counts["vias"])
    counts.update(commit.rejections)
    # The fanouts stamp Type VII on a via they put in a pad or paste opening
    # (#962), and a re-placed via carries its own spec (#741): neither reaches
    # the board through make_via, so say which ones.
    counts["protection_unwritten"] = disclose_unwritten_via_protection(
        [v for r in results_data.get("results", [])
         for v in (r.get("new_vias") or [])]
        + list(results_data.get("all_swap_vias") or []),
        net_name_for, pcb_data, "route apply")
    return counts


def apply_planes_results(board, *, pcb_data,
                         new_vias=None, new_segments=None, new_zones=None,
                         ripped_net_ids=None, swap_data=None,
                         strip_segments=None,
                         message: str = "KiCadRoutingTools: planes") -> dict:
    """Apply planes-tab results (zones + stitch vias + tracks) in one commit.

    Each input is a list of dicts (see planes_gui callers for the exact
    keys). Returns counts and the list of skipped zones (those whose
    net+layer already had a zone on the board).

    ripped_net_ids: nets whose existing tracks/vias were ripped to clear a
    blocked pad repair - their old copper is deleted in this same commit before
    the re-routed copper (in new_segments/new_vias) is added (issue #112).

    strip_segments: input copper the step's finalize passes withdrew from
    pcb_data (create_plane's `reconnect_strips`, #508 findings 1-2) --
    Segments and Vias, deleted individually before anything else: segments
    counted and width-preferring (`strip_listed_tracks`, #1556), vias by
    position and net. The SWIG tab has always applied these; this applier
    did not take them, so the stripped copper stayed on the live board.

    swap_data: the in-memory ripped-net reconnect's swap/modification channels
    (#484 H3). A target swap exchanges stubs between two nets, so it can touch
    the copper of nets that were never ripped - which the whole-net delete above
    does not cover. Applied BEFORE any new copper, because the routes were
    computed assuming the swaps.
    """
    counts = {"tracks": 0, "vias": 0, "zones": 0, "zones_skipped": 0,
              "zones_replaced": 0, "removed": 0}
    skipped: list[tuple[str, str]] = []

    def name_for(net_id):
        if pcb_data is None or net_id is None:
            return None
        net = pcb_data.nets.get(net_id)
        return net.name if net is not None else None

    # Which (net, layer) pairs already POUR, and per pair the pours a
    # `replace_existing` zone supersedes -- exactly the zones the CLI writer
    # drops from the file (plane_io.filter_zones_from_content; a footprint's
    # zones are not board zones): a pour goes only when this run replaces
    # every copper layer it covers (#1299). Teardrops and rule areas are no
    # pour (#1164): they neither block a pour as a duplicate nor get replaced.
    replaced_keys = {(zd.get('net_name') or name_for(zd.get('net_id')) or "",
                      zd.get('layer', 'F.Cu'))
                     for zd in (new_zones or [])
                     if zd.get('replace_existing') and not zd.get('keepout')}
    existing, replaceable, zone_names = _live_pours(board, replaced_keys)
    removed_zone_ids: set = set()

    with begin_commit(board, message) as commit:
        strips = list(strip_segments or ())
        if strips:
            from routing_utils import pos_key
            _n, _left = strip_listed_tracks(
                commit, board, [x for x in strips if hasattr(x, 'start_x')],
                name_for)
            _vkeys = {(pos_key(x.x, x.y), name_for(x.net_id))
                      for x in strips if not hasattr(x, 'start_x')}
            for vv in (commit.vias() if _vkeys else ()):
                vname = ((getattr(vv.net, "name", "") or "")
                         if vv.net is not None else "")
                vx, vy = _vec_xy_mm(vv.position)
                if (pos_key(vx, vy), vname) in _vkeys:
                    commit.remove(vv)
                    _n += 1
            counts["removed"] += _n
            counts["stripped"] = _n
            _report_unmatched_strip("segment", _left)
        # Delete the ripped nets' existing copper before adding the re-routed
        # copper, so it is one undo step and the repair trace can't short the
        # still-present blocker (issue #112).
        if ripped_net_ids:
            ripped_names = {name_for(r) for r in ripped_net_ids if name_for(r)}
            if ripped_names:
                for item in commit.tracks() + commit.vias():
                    tn = (getattr(item.net, "name", "") or "") if item.net is not None else ""
                    if tn in ripped_names:
                        commit.remove(item)
                        counts["removed"] += 1
        # Reconnect swap/modification channels (#484 H3), before the adds: the
        # new copper was routed assuming these swaps are already in place.
        if swap_data and any(swap_data.get(k) for k in
                             ('single_ended_target_swap_info',
                              'target_swap_info',
                              'all_segment_modifications',
                              'pad_swaps')):
            counts["swapped_items"] = _apply_board_swaps(
                commit, board, swap_data, pcb_data)
        for vd in (new_vias or []):
            layers = vd.get('layers') or ['F.Cu', 'B.Cu']
            top = layers[0]
            bot = layers[-1] if len(layers) >= 2 else 'B.Cu'
            commit.add(make_via(
                commit.net_map,
                vd['x'], vd['y'], vd['size'], vd['drill'],
                top_layer=top, bottom_layer=bot,
                net_name=name_for(vd.get('net_id')),
                tenting_attrs=vd.get('tenting_attrs'),
                via_type=vd.get('via_type'),
                free=bool(vd.get('free')),
            ))
            counts["vias"] += 1

        for sd in (new_segments or []):
            start = sd['start']
            end = sd['end']
            commit.add(make_track(
                commit.net_map,
                start[0], start[1], end[0], end[1],
                sd['width'], sd['layer'],
                net_name=name_for(sd.get('net_id')),
            ))
            counts["tracks"] += 1

        for zd in (new_zones or []):
            if zd.get('keepout'):
                # NPTH-slot copper-pour keep-out rule area (#448) -- the CLI's
                # generate_keepout_zone_sexpr. This loop used to build it as a
                # net-less COPPER zone on F.Cu.
                kname = zd.get('name', '')
                if kname and kname in zone_names:
                    counts["zones_skipped"] += 1
                    continue
                try:
                    commit.add(make_keepout_zone(
                        zd['polygon_points'], zd.get('layers') or [],
                        name=kname))
                    counts["zones"] += 1
                except Exception as e:                           # noqa: BLE001
                    print(f"Failed to add NPTH-slot keepout {kname}: {e}")
                continue
            net_name = zd.get('net_name') or name_for(zd.get('net_id'))
            layer = zd.get('layer', 'F.Cu')
            key = (net_name or "", layer)
            if zd.get('replace_existing') and key in replaceable:
                # "Skip existing zones" UNTICKED (route_planes.py without
                # --skip-existing-zones): the engine replaces this net's pour
                # on the layer, so the old one goes, as the CLI writer drops
                # it. Once per pair -- a shared layer's split returns several
                # polygons for one net, and the later ones must not delete the
                # earlier -- and once per pour: a multi-layer pour is listed
                # under each of its layers.
                for old in replaceable.pop(key):
                    if id(old) in removed_zone_ids:
                        continue
                    removed_zone_ids.add(id(old))
                    commit.remove(old)
                    counts["zones_replaced"] += 1
                existing.discard(key)
                print(f"Replacing existing zone for '{key[0]}' on {key[1]}")
            elif key in existing:
                skipped.append(key)
                counts["zones_skipped"] += 1
                continue
            try:
                commit.add(make_zone(
                    commit.net_map,
                    polygon_mm=zd['polygon_points'],
                    layer_name=layer,
                    net_name=net_name,
                    clearance_mm=zd.get('clearance', 0.2),
                    min_thickness_mm=zd.get('min_thickness', 0.1),
                    priority=int(zd.get('priority', 0) or 0),
                    thermal_relief=bool(zd.get('thermal_relief')),
                    holes=zd.get('holes') or (),
                ))
                counts["zones"] += 1
            except Exception as e:
                print(f"Warning: skipped zone for '{net_name}' on {layer}: {e}")

    counts["_skipped_keys"] = skipped
    # What KiCad KEPT (create_items_checked), and what it refused.
    counts["tracks"] = commit.kept("Track", counts["tracks"])
    counts["vias"] = commit.kept("Via", counts["vias"])
    counts["zones"] = commit.kept("Zone", counts["zones"])
    counts.update(commit.rejections)
    # GND return vias the planes tab stamped Type VII (#962), and re-placed
    # vias carrying their own spec: make_via writes neither.
    counts["protection_unwritten"] = disclose_unwritten_via_protection(
        new_vias, name_for, pcb_data, "planes apply")
    return counts


def apply_oracle_reconnect(board, *, nets, config, pcb_data,
                           track_via_clearance, hole_to_hole_clearance,
                           progress_callback=None,
                           net_clearances_by_name=None,
                           net_widths_by_name=None,
                           message: str = "KiCadRoutingTools: oracle reconnect") -> dict:
    """GUI/stress parity (#364): run the kicad-oracle recheck the CLI plane
    repair front runs on its written output, against a temp snapshot of the
    LIVE board, and apply the routed copper back in one commit.

    Temp-saves the board via save_board_snapshot (SaveCopyOfDocument -- never
    touches the user's open file), lets oracle_reconnect route the links
    kicad-cli reports missing, then adds the returned segments/vias. Net names
    come from pcb_data (kipy assigns nets by name). Best-effort: returns {} and
    skips quietly when kicad-cli is unavailable or anything fails. The IPC
    analogue of the SWIG planes tab's temp-save + PCB_TRACK/PCB_VIA apply.

    `net_clearances_by_name` (#1137) and `net_widths_by_name` (#1133) are the
    engine run's resolved class map and per-net width maps keyed by net NAME
    (kicad_oracle.oracle_net_widths_by_name): the snapshot numbers its nets
    afresh, so an id-keyed map would land on other nets, and the oracle
    re-keys them onto each parse. For the same reason the oracle hands its
    copper back on pcb_data's ids (`net_ids_by_name`), which `name_for` below
    reads -- the SWIG front's run_kicad_oracle_on_live_board does the same."""
    from kicad_oracle import oracle_reconnect, find_kicad_cli, oracle_net_ids_by_name
    from routing_utils import pos_key
    import os
    import tempfile
    # #713: a bare {} here made "the oracle could not run" byte-identical to
    # "the oracle ran and found everything connected" -- both an empty dict,
    # both silent. `oracle_reconnect` itself reports {'available', 'reason',
    # 'why'}; this front used to drop that on the floor before ever calling
    # it. Say WHICH refusal it was so the caller can disclose it.
    if find_kicad_cli() is None:
        return {'available': False, 'reason': 'no_link_source',
                'why': 'kicad-cli not found and no other source is enabled'}
    if not nets:
        return {'available': False, 'reason': 'no_nets',
                'why': 'no nets were handed to the oracle leg'}

    def name_for(net_id):
        if pcb_data is None or net_id is None:
            return None
        n = pcb_data.nets.get(net_id)
        return n.name if n is not None else None

    with tempfile.NamedTemporaryFile(suffix='.kicad_pcb', delete=False) as f:
        tmp = f.name
    try:
        save_board_snapshot(tmp)
        # #490: the snapshot is written with include_project=False, so it has NO
        # sibling .kicad_pro. Without project_from the exact-fill link source
        # refills at STOCK netclass rules instead of the ones the board routed
        # to, and the resulting phantom divergence looks like a routing bug.
        # Stage the REAL project's netclasses off the open board's own path.
        try:
            _proj_from = get_board_full_path()
        except Exception:
            _proj_from = None
        orc = oracle_reconnect(
            tmp, nets, config,
            project_from=_proj_from,
            track_via_clearance=track_via_clearance,
            hole_to_hole_clearance=hole_to_hole_clearance,
            progress_callback=progress_callback,
            net_clearances_by_name=net_clearances_by_name,
            net_widths_by_name=net_widths_by_name,
            net_ids_by_name=(oracle_net_ids_by_name(pcb_data.nets)
                             if pcb_data is not None else None))
    finally:
        try:
            os.unlink(tmp)
        except OSError:
            pass

    new_segments = orc.get('new_segments') or []
    new_vias = orc.get('new_vias') or []
    removed_segments = orc.get('removed_segments') or []
    removed_vias = orc.get('removed_vias') or []
    # #962: the oracle's vias are new copper. One placed in a pad or paste
    # opening needs Type VII, decided by the core the CLI fronts use
    # (fab_notes.via_protection_stamps), as the SWIG front's
    # run_kicad_oracle_on_live_board does. Pads do not move during routing, so
    # pcb_data's pads and paste openings are the board's.
    if new_vias and pcb_data is not None:
        try:
            from fab_notes import (via_protection_stamps, apply_stamps_in_memory,
                                   print_via_protection_record)
            _st962, _rec962 = via_protection_stamps(new_vias, [], pcb_data)
            apply_stamps_in_memory(_st962)
            print_via_protection_record(_rec962, 'KiCad-oracle (IPC)')
            orc['via_in_pad'] = _rec962
        except Exception as _e962:                               # noqa: BLE001
            print(f"KiCad-oracle (IPC): via protection stamp skipped: {_e962}")
    if new_segments or new_vias or removed_segments or removed_vias:
        with begin_commit(board, message) as commit:
            # #508 finding 15: the oracle strips its stranded fragments from the
            # temp file and from pcb_data, but the LIVE board still holds that
            # copper. Delete it FIRST, so a new emission at the same position is
            # never collateral damage of the removal pass.
            if removed_segments:
                # Counted, layer-keyed and width-preferring (#1556).
                strip_listed_tracks(commit, board, removed_segments,
                                    lambda nid: name_for(nid) or '')
            if removed_vias:
                _via_keys = {(pos_key(v.x, v.y), name_for(v.net_id) or '')
                             for v in removed_vias}
                for vv in commit.vias():
                    vname = ((getattr(vv.net, "name", "") or "")
                             if vv.net is not None else "")
                    vx, vy = _vec_xy_mm(vv.position)
                    if (pos_key(vx, vy), vname) in _via_keys:
                        commit.remove(vv)
            for s in new_segments:
                commit.add(make_track(
                    commit.net_map, s.start_x, s.start_y, s.end_x, s.end_y,
                    s.width, s.layer, net_name=name_for(s.net_id)))
            for v in new_vias:
                layers = getattr(v, 'layers', None) or ['F.Cu', 'B.Cu']
                commit.add(make_via(
                    commit.net_map, v.x, v.y, v.size, v.drill,
                    top_layer=layers[0], bottom_layer=layers[-1],
                    net_name=name_for(v.net_id),
                    tenting_attrs=getattr(v, 'tenting_attrs', None),
                    via_type=getattr(v, 'via_type', None)))
        disclose_unwritten_via_protection(new_vias, name_for, pcb_data,
                                          "KiCad-oracle apply")
    return orc


def apply_plane_copper_cleanup(board, *, net_names, clearance, grid_step,
                               board_edge_clearance, progress_callback=None,
                               message: str = "KiCadRoutingTools: plane cleanup") -> dict:
    """CLI/GUI parity: apply pcb_modification.compute_plane_copper_cleanup's
    delta (the SAME core the CLI clean_plane_copper front runs) to the LIVE
    board in one commit -- dead-end trims, stub-gap snaps, micro-shift / soft-
    joint connectors (set11 plane shorts). Best-effort: returns {} on any
    failure so it can never break the already-applied plane result. The IPC
    analogue of the SWIG planes tab's GetTracks/RemoveNative/PCB_TRACK loop;
    live copper is matched by unordered endpoint pair + net name (pos_key), the
    same key style apply_routing_results uses for its dead-end strip."""
    from kicad_parser import build_pcb_data_from_board
    from pcb_modification import compute_plane_copper_cleanup
    from routing_utils import pos_key
    if not net_names:
        return {}
    pcb = build_pcb_data_from_board(board)
    # progress_callback: the shared 13-pass pipeline is silent, and the GUI
    # runs this on the UI thread during apply, so without it a slow cleanup
    # reads as a hang.
    # board_edge_clearance: the board's own copper-to-edge rule pinned up to
    # the fab floor (#1689), never the plane-zone inset.
    delta = compute_plane_copper_cleanup(pcb, net_names, clearance, grid_step,
                                         board_edge_clearance,
                                         progress_callback=progress_callback)
    if delta.is_empty:
        return {"removed": 0, "added": 0, "snapped": 0}

    def name_for(net_id):
        n = pcb.nets.get(net_id)
        return (n.name if n is not None else "") or ""

    via_keys = set()
    for v in delta.vias_to_remove:
        via_keys.add((pos_key(v.x, v.y), name_for(v.net_id)))

    removed = added = 0
    with begin_commit(board, message) as commit:
        # Counted, layer-keyed and width-preferring, as clean_plane_copper's
        # file strip (#1556).
        removed += strip_listed_tracks(commit, board, delta.segments_to_remove,
                                       name_for)[0]
        if via_keys:
            for vi in commit.vias():
                vname = (getattr(vi.net, "name", "") or "") if vi.net is not None else ""
                vx, vy = _vec_xy_mm(vi.position)
                if (pos_key(vx, vy), vname) in via_keys:
                    commit.remove(vi)
                    removed += 1
        for s in delta.connectors:
            commit.add(make_track(
                commit.net_map, s.start_x, s.start_y, s.end_x, s.end_y,
                s.width, s.layer, net_name=name_for(s.net_id) or None))
            added += 1
    return {"removed": removed, "added": added, "snapped": delta.snapped}


def apply_castellated_landing_retract(
        board, *, board_edge_clearance,
        message: str = "KiCadRoutingTools: castellated landing retract") -> int:
    """CLI/GUI parity twin of pcb_modification.retract_castellated_landings
    (run-6 fix 1.7): compute the shared castellated-landing retract delta on
    PCBData built from the LIVE board, then move the matching live track
    endpoints in one commit. Returns the number of endpoints moved.

    IPC counterpart of the SWIG GUI's in-place PCB_TRACK mutation: kipy has no
    in-place edit, so the moved tracks ride the commit's update_items channel.
    Tracks are matched by rounded endpoint pair + net NAME (the only stable
    identifier between PCBData's synthetic net_ids and kipy's Net objects).
    Best-effort -- a failure never blocks an already-applied routing result."""
    if not board_edge_clearance or board_edge_clearance <= 0:
        return 0
    try:
        from kicad_parser import build_pcb_data_from_board
        from pcb_modification import compute_castellated_landing_retract
        from routing_utils import pos_key

        pcb = build_pcb_data_from_board(board)
        delta = compute_castellated_landing_retract(pcb, board_edge_clearance)
        if delta.is_empty:
            return 0

        def name_for(net_id):
            n = pcb.nets.get(net_id) if net_id is not None else None
            return (n.name if n is not None else "") or ""

        moves = {}
        for s, end, nx, ny in delta.moves:
            moves[(pos_key(s.start_x, s.start_y), pos_key(s.end_x, s.end_y),
                   name_for(s.net_id))] = (end, nx, ny)

        moved = 0
        with begin_commit(board, message) as commit:
            for t in commit.tracks():
                sx, sy = _vec_xy_mm(t.start)
                ex, ey = _vec_xy_mm(t.end)
                tname = (getattr(t.net, "name", "") or "") if t.net is not None else ""
                mv = moves.get((pos_key(sx, sy), pos_key(ex, ey), tname))
                if mv is None:
                    continue
                end, nx, ny = mv
                if end == 'start':
                    t.start = vec_mm(nx, ny)
                else:
                    t.end = vec_mm(nx, ny)
                commit.update(t)
                moved += 1
        if moved:
            print(f"  Castellated landings: {moved} track end(s) retracted "
                  f"inside the edge-clearance zone (pad_prop_castellated)")
        return moved
    except Exception as e:
        print(f"  (skipped castellated-landing retract: {e})")
        return 0


# --- DRC settings write-back (issue #160) -----------------------------------
#
# The CLI route/route_diff/route_planes auto-fix the OUTPUT project's DRC
# floors + Default net class + non-routing severities to the routed values so
# the user's manual DRC only flags genuine problems. The old SWIG GUI did the
# same to the LIVE board via pcbnew's board.GetDesignSettings().
#
# kipy exposes NO setter for design settings, net classes, or rule severities
# (the Project API is read-only for these), so the IPC plugin cannot push the
# change into KiCad's in-memory project. Instead we edit the sibling
# `.kicad_pro` on disk via the shared file path -- exactly what the CLI does --
# and the caller tells the user to RELOAD the project. KiCad holds the project
# in memory and overwrites an externally-edited `.kicad_pro` on its next
# save/close, so without a reload the edit is silently lost (never harmful: the
# fixer only ever loosens, and never touches the `.kicad_pcb`).

def write_drc_settings_to_project(board, *, clearance=None, hole_to_hole=None,
                                  edge_clearance=None, track_width=None,
                                  via_diameter=None, via_drill=None,
                                  keep_thermal=False, diff_pair_gap=None,
                                  diff_pair_width=None,
                                  clamp_nondefault_netclasses=False,
                                  copper_holes=True, hole_clearance=None,
                                  class_ceiling=None
                                  ) -> Optional[str]:
    """Loosen the open project's `.kicad_pro` DRC floors to the routed values.

    Returns the `.kicad_pro` path written (the caller should prompt the user to
    reload the project), or None if the live board's project file could not be
    located on disk -- e.g. an unsaved board, where there is no sibling
    `.kicad_pro` to edit yet.

    `clamp_nondefault_netclasses` is #439/#768's writeback half: lower each
    NON-Default class to the routed floor. It defaults False here and NOT to
    `fix_project_for_output`'s own True, because the CLI switches it on the
    PRESENCE of `--clearance` while this function is always called with a
    clearance value -- so inheriting that default made every IPC writeback
    clamp, including runs on #768's OMITTED branch, where the tabs priced each
    net at its OWN class and the writeback then rewrote the class narrower than
    the run had honoured. The caller decides, off the Min-Clearance override
    (`gui_utils.apply_drc_settings_fix`).

    `copper_holes` False keeps the board's copper-to-hole floor: a bare pour
    step drew no track or via near a hole (#1319, plane_fix_kwargs).

    `hole_clearance` is the copper-to-hole floor the step HELD, lowered only
    to what its own copper needs (#1369/#1493/#1568/#1577, the CLI mains'
    step_hole_clearance); None writes the copper clearance, as before.
    `class_ceiling` is the raw Clearance ceiling the clamped classes land at,
    min(class, ceiling) (#1492). Both are fix_project_for_output's own, which
    the fanout's shared fanout_fix_kwargs now returns: without them here every
    fanout writeback raised TypeError into the except below.
    """
    from fix_kicad_drc_settings import fix_project_for_output

    pcb_path = get_board_full_path()
    if not pcb_path:
        return None
    try:
        return fix_project_for_output(
            pcb_path, input_pcb=None,
            clearance=clearance, hole_to_hole=hole_to_hole,
            edge_clearance=edge_clearance, track_width=track_width,
            via_diameter=via_diameter, via_drill=via_drill,
            diff_pair_gap=diff_pair_gap, diff_pair_width=diff_pair_width,
            keep_thermal=keep_thermal,
            clamp_nondefault_netclasses=clamp_nondefault_netclasses,
            copper_holes=copper_holes, hole_clearance=hole_clearance,
            class_ceiling=class_ceiling, minima=live_board_minima(),
            verbose=True)
    except Exception as e:
        print(f"(skipped DRC-settings write-back: {e})")
        return None


def live_board_minima():
    """The smallest track, via, drill, ring and hole on the board as KiCad
    holds it (fix_kicad_drc_settings.scan_board_minima), for a writeback of
    the open board's floors; None when it cannot be read.

    The writeback's own scan reads the board's FILE, and that lacks what was
    laid since the user last saved: a step that rescued a net with a 0.25 mm
    via left a 0.45 mm minimum beside it, a DRC error in KiCad that the command
    line's board does not have."""
    import os
    import shutil
    import tempfile
    from copy_board import SIBLING_EXTS
    from fix_kicad_drc_settings import scan_board_minima
    d = tempfile.mkdtemp(prefix='krt_minima_')
    try:
        copy = os.path.join(d, 'board.kicad_pcb')
        save_board_snapshot(copy)
        # (a via or a pad that a rule of the board's sizes says nothing of
        # the board-wide minimum: the scan reads the rules beside the copy)
        there = os.path.splitext(get_board_full_path() or '')[0]
        for ext in SIBLING_EXTS:
            if os.path.isfile(there + ext):
                shutil.copy2(there + ext, os.path.splitext(copy)[0] + ext)
        return scan_board_minima(copy)
    except Exception as e:                                       # noqa: BLE001
        print(f"(the open board's smallest copper not read: {e}; the saved file's stands in)")
        return None
    finally:
        shutil.rmtree(d, ignore_errors=True)


# --- The rules KiCad grades and fills by ------------------------------------

#: A project file's minimums (board.design_settings.rules, in mm) and the field
#: of KiCad 11's kiapi.board.MinimumConstraints that each one is.
_MINIMUMS = {
    'min_clearance': ('min_clearance', 1),
    'min_connection': ('min_connection_width', 3),
    'min_track_width': ('min_track_width', 4),
    'min_via_annular_width': ('min_via_annular_width', 5),
    'min_via_diameter': ('min_via_size', 6),
    'min_through_hole_diameter': ('min_through_drill', 7),
    'min_microvia_diameter': ('min_microvia_size', 8),
    'min_microvia_drill': ('min_microvia_drill', 9),
    'min_copper_edge_clearance': ('copper_edge_clearance', 10),
    'min_hole_clearance': ('hole_clearance', 11),
    'min_hole_to_hole': ('hole_to_hole_min', 12),
}
#: A class's sizes as the project file and as kicad-python spell them. (KiCad
#: 11.0.0-rc1 takes no micro via over its API.)
_CLASS_SIZES = (('clearance', 'clearance'), ('track_width', 'track_width'),
                ('via_diameter', 'via_diameter'), ('via_drill', 'via_drill'),
                ('diff_pair_width', 'diff_pair_track_width'),
                ('diff_pair_gap', 'diff_pair_gap'),
                ('diff_pair_via_gap', 'diff_pair_via_gap'))
_RULE_MESSAGES = None
#: Has a step written rules that the open KiCad was not given?
_RULES_LEFT = [False]


def _rule_messages():
    """{name: class} of the messages KiCad 11 has for a board's minimums and
    for which net is in which class, and kicad-python 0.9.3 has not: made here
    from KiCad's api/proto/board/board_rules.proto, board_commands.proto and
    common/commands/project_commands.proto, the fields used and no more. (A
    message within a message is its bytes on the wire, so one that is only
    handed on is `bytes` here.) In a pool of their own, so a kicad-python that
    has them is no conflict."""
    global _RULE_MESSAGES
    if _RULE_MESSAGES is None:
        from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
        T = descriptor_pb2.FieldDescriptorProto
        raw, text = T.TYPE_BYTES, T.TYPE_STRING             # a list: repeated
        pool, made = descriptor_pool.DescriptorPool(), {}
        for package, messages in (
                ('kiapi.board.commands', (
                    ('Distance', (('value_nm', 1, T.TYPE_INT64),)),
                    ('MinimumConstraints', tuple((n, i, 'Distance') for n, i in _MINIMUMS.values())),
                    ('BoardDesignRules', (('constraints', 1, 'MinimumConstraints'),
                                          ('severities', 6, [raw]), ('exclusions', 7, [raw]))),
                    ('GetBoardDesignRules', (('board', 1, raw),)),
                    ('SetBoardDesignRules', (('board', 1, raw), ('rules', 2, 'BoardDesignRules'))),
                    ('BoardDesignRulesResponse', (('rules', 1, 'BoardDesignRules'),)))),
                ('kiapi.common.commands', (
                    ('Pattern', (('pattern', 1, text), ('netclass', 2, text))),
                    ('Assignment', (('net', 1, text), ('netclasses', 2, [text]))),
                    ('GetNetClassAssignments', (('project', 1, raw),)),
                    ('NetClassAssignmentsResponse', (('assignments', 1, ['Assignment']),
                                                     ('pattern_assignments', 2, ['Pattern']))),
                    ('SetNetClassAssignments', (('project', 1, raw), ('merge_mode', 2, T.TYPE_INT32),
                                                ('pattern_assignments', 4, ['Pattern'])))))):
            f = descriptor_pb2.FileDescriptorProto(
                name=f'krt/{package}.proto', package=package, syntax='proto3')
            for name, fields in messages:
                m = f.message_type.add(name=name)
                for field, number, kind in fields:
                    many = isinstance(kind, list)
                    kind = kind[0] if many else kind
                    own = isinstance(kind, str)
                    m.field.add(name=field, number=number,
                                label=T.LABEL_REPEATED if many else T.LABEL_OPTIONAL,
                                type=T.TYPE_MESSAGE if own else kind,
                                type_name=f'.{package}.{kind}' if own else None)
            pool.Add(f)
            made.update({name: message_factory.GetMessageClass(
                pool.FindMessageTypeByName(f'{package}.{name}')) for name, _fields in messages})
        _RULE_MESSAGES = made
    return _RULE_MESSAGES


def live_project_file() -> str:
    """The open board's .kicad_pro ('' when the board has no path)."""
    import os
    path = get_board_full_path()
    return os.path.splitext(path)[0] + '.kicad_pro' if path else ''


def read_rules(project_file) -> dict:
    """{what: value} of the rules PROJECT_FILE states: the board's minimums
    and severities, what each net class says, the pattern of each net put in
    one. {} where there is no project. Read before a step writes it, for
    set_live_rules."""
    import json
    try:
        with open(project_file, encoding='utf-8') as fh:
            project = json.load(fh)
    except (OSError, ValueError, TypeError):
        return {}
    settings = (project.get('board') or {}).get('design_settings') or {}
    nets = project.get('net_settings') or {}
    rules = {('minimum', k): v for k, v in (settings.get('rules') or {}).items()}
    rules.update({('severity', k): v
                  for k, v in (settings.get('rule_severities') or {}).items()})
    for c in nets.get('classes') or []:
        rules.update({('class', c.get('name'), k): v for k, v in c.items()})
    for p in nets.get('netclass_patterns') or []:
        rules['pattern', p.get('pattern'), p.get('netclass')] = True
    return rules


def _same_rule(a, b) -> bool:
    """One value of a rule, to a nanometre."""
    numbers = all(isinstance(v, (int, float)) for v in (a, b))
    return abs(a - b) < 1e-6 if numbers else a == b


def set_live_rules(project_file, before, board=None) -> str:
    """Give the open KiCad the rules a step has written into PROJECT_FILE,
    which stated BEFORE (read_rules) till then. Returns '' where KiCad has
    them, else what is left for the user to do.

    KiCad keeps the rules it loaded. Its DRC graded a step's fine copper by
    them (852 findings on a board that was clean), its filler filled by them,
    and the user's next save wrote them over the file, so that a reload did not
    help either. KiCad 11 takes them over its API; an older one does not. Only
    what the step changed: anything else may be the user's own edit in Board
    Setup, which the file does not have before KiCad saves it."""
    reload = "reload the project (close and open it, or File - Revert) so that KiCad uses them"
    try:
        board = board if board is not None else get_board()
        kicad, doc, said = board._kicad, board._doc.SerializeToString(), _rule_messages()
        now = read_rules(project_file)
        new = {k for k, v in now.items() if not _same_rule(before.get(k), v)}
        with ipc_lock():
            # (asked even when nothing is new: an older KiCad has no such command)
            rules = kicad.send(said['GetBoardDesignRules'](board=doc),
                               said['BoardDesignRulesResponse']).rules
            minimums = [(field, now['minimum', key]) for key, (field, _n) in _MINIMUMS.items()
                        if ('minimum', key) in new]
            if minimums:
                # A minimum the message does not state KiCad sets to 0, and it
                # drops the severities and exclusions left out: they go back as
                # they came, a minimum of a later KiCad's too. The rest of what
                # it sent (sizes, teardrops, ...) it keeps where it is left out.
                came = rules.constraints.SerializeToString()
                rules.DiscardUnknownFields()
                rules.constraints.ParseFromString(came)
                for field, mm in minimums:
                    getattr(rules.constraints, field).value_nm = _mm_to_nm(mm)
                kicad.send(said['SetBoardDesignRules'](board=doc, rules=rules),
                           said['BoardDesignRulesResponse'])
            named = {k[1] for k in new if k[0] == 'class'}
            if named:
                live = board.get_project()
                has = {c.name: c for c in live.get_net_classes()}
                classes = []
                for name in sorted(named):
                    c = has.get(name) or _class_like(has['Default'], name, now.get(('class', name, 'priority')))
                    for key, attr in _CLASS_SIZES:
                        mm = now.get(('class', name, key))
                        if isinstance(mm, (int, float)) and (name not in has or ('class', name, key) in new):
                            _set_class_size(c, attr, _mm_to_nm(mm))
                    classes.append(c)
                live.set_net_classes(classes)
            patterns = [{'pattern': k[1], 'netclass': k[2]} for k in sorted(new) if k[0] == 'pattern']
            if patterns:
                from google.protobuf.empty_pb2 import Empty
                from kipy.proto.common.types import MapMergeMode
                kicad.send(said['SetNetClassAssignments'](
                    project=_live_project(board).document.project.SerializeToString(),
                    merge_mode=MapMergeMode.MMM_MERGE, pattern_assignments=patterns), Empty)
        # (a severity lowered at the user's wish: only the file has it)
        left = any(k[0] == 'severity' for k in new)
    except Exception as e:                                       # noqa: BLE001
        # (a stand-in, or a KiCad 10: it answers that it has no such command)
        if board is not None and hasattr(board, '_kicad') and not _no_such_command(e):
            print(f"(the running KiCad was not given the new rules: {e})")
        left = True
    _RULES_LEFT[0] = _RULES_LEFT[0] or left
    return reload if left else ''


def take_live_rules(board) -> list:
    """The reverse of set_live_rules: what the user has changed in Board Setup
    since the project was last saved goes into its file, where the plugin, the
    engines and the steps' children read the rules. Returns [what changed].

    Called wherever the open board is read (build_pcb_data_from_board): until
    the user saved, a step went by the rules of before his change. KiCad
    writes the same into that file whenever it saves a copy of the board. Not
    where a step's own rules did not reach KiCad (the file is ahead of it
    then), and an older KiCad does not tell. A rule the file does not state
    stays unstated, but for a class or an assignment that is new."""
    import json
    import os
    path = live_project_file() if hasattr(board, '_kicad') and not _RULES_LEFT[0] else ''
    if not os.path.isfile(path):
        return []
    try:
        kicad, said = board._kicad, _rule_messages()
        with ipc_lock():
            rules = kicad.send(said['GetBoardDesignRules'](board=board._doc.SerializeToString()),
                               said['BoardDesignRulesResponse']).rules
            classes = board.get_project().get_net_classes()
            puts = kicad.send(said['GetNetClassAssignments'](
                project=_live_project(board).document.project.SerializeToString()),
                said['NetClassAssignmentsResponse'])
        with open(path, encoding='utf-8') as fh:
            project = json.load(fh)
        changed = []

        def say(where, key, mm, new=False):
            if (key in where or new) and not _same_rule(where.get(key), mm):
                changed.append(f"{where.get('name', '')} {key} {where.get(key)} -> {mm}".strip())
                where[key] = mm
        minimums = ((project.get('board') or {}).get('design_settings') or {}).get('rules') or {}
        for key, (field, _n) in _MINIMUMS.items():
            say(minimums, key, getattr(rules.constraints, field).value_nm / 1e6)
        nets = project.setdefault('net_settings', {})
        rows = {c.get('name'): c for c in nets.setdefault('classes', [])}
        for c in classes:
            row = rows.get(c.name)
            if row is None and len(c.constituents or ()) < 2:       # (more: a net's own mix of classes)
                row = {'name': c.name, 'priority': c.priority}
                nets['classes'].append(row)
                changed.append(f"the class {c.name}")
            for key, attr in _CLASS_SIZES:
                v = getattr(c, attr)
                # (a size of 0 in the file KiCad reads as none, and holds its
                # own stock size: no change of the user's)
                if row is not None and v is not None and row.get(key) != 0:
                    say(row, key, v / 1e6, new=c.name != 'Default')
        patterns = [{'netclass': p.netclass, 'pattern': p.pattern} for p in puts.pattern_assignments]
        pairs = lambda rows: {(p.get('pattern'), p.get('netclass')) for p in rows}                 # noqa: E731
        if pairs(patterns) != pairs(nets.get('netclass_patterns') or []):
            nets['netclass_patterns'] = patterns
            changed.append("which nets are in which class")
        named = {a.net: list(a.netclasses) for a in puts.assignments}
        if named != {n: [c] if isinstance(c, str) else list(c)
                     for n, c in (nets.get('netclass_assignments') or {}).items()}:
            nets['netclass_assignments'] = named
            changed.append("which nets are in which class")
    except Exception as e:                                       # noqa: BLE001
        if not _no_such_command(e):
            print(f"(the open KiCad's rules not read: {e}; the saved project's hold)")
        return []
    if changed:
        tmp = path + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as fh:
            json.dump(project, fh, indent=2)
            fh.write('\n')
        os.replace(tmp, path)
        print(f"Board Setup, changed in KiCad since the project was saved: {'; '.join(changed)}")
    return changed


#: (project file, records) the open KiCad was last given.
_RECORDS_GIVEN = [None]


def keep_live_records(project_file, board=None) -> bool:
    """Give the open KiCad the plugin's records in PROJECT_FILE
    (`kicad_routing_tools`: the protected nets, the impedances, ...), as main's
    plugin puts them on its live board. True when KiCad has them, or there are
    none.

    KiCad's save writes the project file from what it loaded, so the user's
    next one dropped them: a pair routed coupled was then a net like any other
    to the step after it. A text variable of the project KiCad keeps, and
    writes into the board as one of its properties at each save; there
    tool_records reads them. Setting it has KiCad save its project at once, so
    the file is put back as it was."""
    import tool_records
    records = tool_records.project_namespace(project_file)
    text = tool_records.as_text(records)
    if not records or _RECORDS_GIVEN[0] == (project_file, text):
        return True
    try:
        board = board if board is not None else get_board()
        from kipy.project_types import TextVariables
        new = TextVariables(None)
        new[tool_records.BOARD_PROPERTY] = text
        with ipc_lock():
            with open(project_file, 'rb') as fh:
                held = project_file, fh.read()
            _live_project(board).set_text_variables(new)
            _restore_project_file(held)
    except Exception as e:                                       # noqa: BLE001
        # (a stand-in has no project of KiCad's)
        if hasattr(board, '_kicad'):
            print(f"(the running KiCad was not given the plugin's records: {e}; its next save drops them)")
        return False
    _RECORDS_GIVEN[0] = (project_file, text)
    return True


def _live_project(board):
    """kicad-python's Project of BOARD. (KiCad's own word for the project's
    folder lacks the closing separator 11.0.0-rc1 then compares it with.)"""
    import os
    project = board.get_project()
    project.document.project.path = os.path.join(project.document.project.path, '')
    return project


def _set_class_size(c, attr, nm):
    """Net class C's size ATTR. (kicad-python's setter of the via diameter
    needs the stack that KiCad leaves empty where a class states none.)"""
    if attr == 'via_diameter' and not c.proto.board.via_stack.copper_layers:
        c.proto.board.via_stack.copper_layers.add()
    setattr(c, attr, nm)


def _class_like(default, name, priority=None):
    """A net class NAME for KiCad with all that DEFAULT says but its PRIORITY."""
    from kipy.project_types import NetClass
    p = type(default.proto)()
    p.CopyFrom(default.proto)
    p.name = name
    p.priority = priority if isinstance(priority, int) else p.priority
    p.constituents[:] = [name]
    return NetClass(p)


def _no_such_command(error) -> bool:
    """Did KiCad answer that it does not know the command?"""
    from kipy.proto.common.envelope_pb2 import ApiStatusCode
    return getattr(error, 'code', None) == ApiStatusCode.AS_UNHANDLED


# --- Footprint moves (decoupling-cap optimization, issue #130) --------------

def apply_footprint_moves(board, placements, via_moves=None, new_segments=None,
                          pcb_data=None,
                          message: str = "KiCadRoutingTools: optimize cap placement",
                          applied_out=None) -> int:
    """Move footprints to new positions / orientations in one commit (#130).

    `placements` is the list returned by
    placement.fanout_clearance.repair_fanout_clearance -- dicts carrying
    `reference`, `new_x`, `new_y` (mm) and `new_rotation` (degrees). Each
    footprint is looked up by reference on the live board and its position +
    orientation set; the IPC analogue of the SWIG GUI's
    FindFootprintByReference / SetPosition / SetOrientationDegrees. Returns the
    number of footprints actually moved.

    `via_moves` / `new_segments` carry the via NUDGE with reconnect (#313): the
    same repair engine also shifts a boxed-in cap's offending fanout via off the
    pad and adds connector copper back to the stub start. The CLI applies these
    through write_placed_output; without them here the via stays put and the
    graze the summary claims to have fixed persists. `via_moves` is a list of
    (old_x, old_y, via_dict) as the engine returns it. Moves ride the SAME
    commit as the placements so the board never sits in a half-repaired state.

    A placement names a PCBData KEY, which for a duplicated reference is
    `TP4~2` (#726), so the live footprints are keyed the way both parse paths
    key them -- by bare reference the second block was never found. A part
    that draws the board's own outline (#829, `owns_board_outline` in
    `pcb_data`) is NOT moved and is named: moving it would resize the board,
    where the CLI's write_placed_output raises. `applied_out`, when given, is
    extended with the placements actually applied.
    """
    from kicad_parser import _fp_reference, disambiguate_references
    from routing_utils import pos_key
    try:
        from kipy.geometry import Angle
    except Exception:
        Angle = None

    placements = list(placements or [])
    via_moves = list(via_moves or [])
    new_segments = list(new_segments or [])
    if not placements and not via_moves and not new_segments:
        return 0

    def _net_name_of(d):
        """Engine dicts carry pcb_data's synthetic net_id; kipy needs the NAME
        (kipy.Net.code is unreliable on KiCad 10). Prefer an explicit net_name
        when the engine supplied one."""
        name = d.get('net_name')
        if name:
            return name
        if pcb_data is None:
            return None
        net = pcb_data.nets.get(d.get('net_id'))
        return net.name if net is not None else None

    moved = 0
    with begin_commit(board, message) as commit:
        _live = list(board.get_footprints())
        _raw = []
        for fp in _live:
            ref = _fp_reference(fp)
            if not ref:
                try:
                    ref = "#" + str(fp.id.value)
                except Exception:                                # noqa: BLE001
                    ref = "?"
            _raw.append(ref)
        fps = dict(zip(disambiguate_references(_raw), _live))
        not_moved = []
        for p in placements:
            ref = p.get("reference")
            fp = fps.get(ref)
            if fp is None:
                not_moved.append(f"{ref} (not on the live board)")
                continue
            _pd = (pcb_data.footprints.get(ref)
                   if pcb_data is not None else None)
            if getattr(_pd, 'owns_board_outline', False):
                not_moved.append(f"{ref} (draws the board outline, #829)")
                continue
            fp.position = vec_mm(p["new_x"], p["new_y"])
            if Angle is not None and p.get("new_rotation") is not None:
                try:
                    fp.orientation = Angle.from_degrees(float(p["new_rotation"]))
                except Exception:
                    pass  # leave orientation unchanged if the API shape differs
            commit.update(fp)
            moved += 1
            if applied_out is not None:
                applied_out.append(p)
        if not_moved:
            print(f"  NOT MOVED: {', '.join(not_moved)}")

        # Via nudge (#313). Match the OLD position AND the net: a position-only
        # match could delete a DIFFERENT net's via sitting within a micron of the
        # moved via's old spot (parity with
        # placement/writer._remove_vias_at_positions).
        # The nudge deletes the via and re-places an identical one a fraction
        # of a mm away, so it must carry the via's protection spec across or
        # it silently re-tents it (#489 s8). The ENGINE populates
        # vd['tenting_attrs'] (#741) -- legitimately {} for a via that inherits
        # the board's setup -- and the old live via is the fallback, as on the
        # SWIG front. make_via writes it; disclose_unwritten_via_protection
        # says what could not be written.
        from kicad_parser import kipy_via_protection_attrs
        _file_specs = None
        nudged = []
        for old_x, old_y, vd in via_moves:
            old_key = pos_key(old_x, old_y)
            want_net = _net_name_of(vd)
            spec = dict(vd.get('tenting_attrs') or {})
            # The moved via's type (#1268): the dict's, else the live via's
            # own, as main's SWIG nudge reads pcbnew_via_type off the track.
            vtype = vd.get('via_type')
            for vv in commit.vias():
                vname = ((getattr(vv.net, "name", "") or "")
                         if vv.net is not None else "")
                if want_net is not None and vname != want_net:
                    continue
                vx, vy = _vec_xy_mm(vv.position)
                if pos_key(vx, vy) == old_key:
                    if not spec:
                        if _file_specs is None:
                            # Only an older kipy reads the file (the live read
                            # answers otherwise); scanned once, lazily.
                            from kicad_parser import (
                                _kipy_protection_enums,
                                via_protection_attrs_from_path)
                            _file_specs = ({} if _kipy_protection_enums()
                                           else via_protection_attrs_from_path(
                                               get_board_full_path()))
                        spec = kipy_via_protection_attrs(vv, _file_specs)
                    if vtype is None:
                        from kicad_parser import kipy_via_type
                        vtype = kipy_via_type(vv)
                    commit.remove(vv)
                    break
            layers = vd.get('layers') or ['F.Cu', 'B.Cu']
            commit.add(make_via(
                commit.net_map, vd['x'], vd['y'], vd['size'], vd['drill'],
                top_layer=layers[0], bottom_layer=layers[-1],
                net_name=want_net, tenting_attrs=spec, via_type=vtype))
            nudged.append({'x': vd['x'], 'y': vd['y'],
                           'net_id': vd.get('net_id'), 'tenting_attrs': spec})

        # Reconnect copper from the same repair (stub start -> nudged via).
        for nsd in new_segments:
            commit.add(make_track(
                commit.net_map,
                nsd['start'][0], nsd['start'][1],
                nsd['end'][0], nsd['end'][1],
                nsd['width'], nsd['layer'],
                net_name=_net_name_of(nsd),
            ))
    disclose_unwritten_via_protection(
        nudged, lambda nid: _net_name_of({'net_id': nid}), pcb_data,
        "via nudge")
    return moved


def apply_via_protection_stamps(board, stamps, net_name_for, pcb_data=None,
                                message: str = "KiCadRoutingTools: via protection"
                                ) -> int:
    """Write #962's Type VII stamps onto vias ALREADY on the live board.

    `stamps` is `fab_notes.via_protection_stamps`' list of `(via, spec)`, for
    vias the board has (the cap moves put solder on them); the SWIG front's
    twin is `gui_utils.apply_via_protection` on the live PCB_VIA. Each live via
    is matched by position AND net, its spec written through
    `kicad_parser.kipy_set_via_protection`, and all of them updated in ONE
    commit. Returns the number of vias updated; a stamp that finds no live via,
    or a token that cannot be written, is said, not dropped.
    """
    from routing_utils import pos_key
    from kicad_parser import kipy_set_via_protection
    stamps = list(stamps or [])
    if not stamps:
        return 0
    get = lambda v, k: v.get(k) if isinstance(v, dict) else getattr(v, k, None)  # noqa: E731
    want = {}
    for v, spec in stamps:
        want[(pos_key(get(v, 'x'), get(v, 'y')),
              net_name_for(get(v, 'net_id')) or '')] = (v, dict(spec))
    done, unwritten = 0, []
    with begin_commit(board, message) as commit:
        for vv in commit.vias():
            vname = ((getattr(vv.net, "name", "") or "")
                     if vv.net is not None else "")
            vx, vy = _vec_xy_mm(vv.position)
            hit = want.pop((pos_key(vx, vy), vname), None)
            if hit is None:
                continue
            if kipy_set_via_protection(vv, hit[1]):
                unwritten.append(hit[0])
            commit.update(vv)
            done += 1
    if want:
        print(f"  WARNING: {len(want)} via(s) to be declared Type VII were not "
              f"found on the live board (#962): "
              + ', '.join(f"({get(v, 'x'):.3f}, {get(v, 'y'):.3f})"
                          for v, _s in list(want.values())[:6]))
    if unwritten:
        disclose_unwritten_via_protection(unwritten, net_name_for, pcb_data,
                                          "Type VII stamp")
    return done


def _via_from_obj(net_map: NetMap, via, net_name_for) -> object:
    """Build a kipy Via from a kicad_parser.Via dataclass instance."""
    layers = getattr(via, "layers", None) or ["F.Cu", "B.Cu"]
    top = layers[0] if len(layers) >= 1 else "F.Cu"
    bot = layers[1] if len(layers) >= 2 else "B.Cu"
    return make_via(
        net_map, via.x, via.y, via.size, via.drill,
        top_layer=top, bottom_layer=bot,
        net_name=net_name_for(via.net_id),
        tenting_attrs=getattr(via, "tenting_attrs", None),
        via_type=getattr(via, "via_type", None),
        free=getattr(via, "free", False),
    )


def _add_debug_lines(commit: _Commit, results_data: dict) -> int:
    count = 0
    for result in results_data.get("results", []):
        raw_path = result.get("raw_astar_path", [])
        for i in range(len(raw_path) - 1):
            x1, y1 = raw_path[i][0], raw_path[i][1]
            x2, y2 = raw_path[i + 1][0], raw_path[i + 1][1]
            if abs(x1 - x2) > 0.001 or abs(y1 - y2) > 0.001:
                commit.add(make_debug_line((x1, y1), (x2, y2), "User.9"))
                count += 1
        simplified = result.get("simplified_path", [])
        for i in range(len(simplified) - 1):
            x1, y1 = simplified[i][0], simplified[i][1]
            x2, y2 = simplified[i + 1][0], simplified[i + 1][1]
            if abs(x1 - x2) > 0.001 or abs(y1 - y2) > 0.001:
                commit.add(make_debug_line((x1, y1), (x2, y2), "User.8"))
                count += 1
        for start, end in result.get("debug_connector_lines", []):
            commit.add(make_debug_line(start, end, "User.3"))
            count += 1
        for start, end in result.get("debug_stub_arrows", []):
            commit.add(make_debug_line(start, end, "User.4"))
            count += 1
    for start, end in results_data.get("exclusion_zone_lines", []):
        commit.add(make_debug_line(start, end, "User.5"))
        count += 1
    return count


# --- Text move helper -------------------------------------------------------

def move_copper_text_to_silkscreen(board) -> int:
    """Move board-level text (PCB_TEXT, PCB_TEXTBOX) off copper layers -- the
    IPC twin of kicad_writer.move_copper_text_to_silkscreen and main's
    gui_utils.move_copper_text_off_copper_board (#2104).

    Both fronts ask `kicad_parser.copper_text_destination` with the layer's
    file token: F.Cu -> F.SilkS, B.Cu -> B.SilkS, any inner copper layer ->
    Cmts.User. Footprint text is not touched (board.get_text() lists board
    items only). Read through get_text(), never get_shapes(): kipy's
    get_shapes() leaves text out, so a mover reading it moved nothing.

    Returns the count of moved items. Wrapped in its own commit so it
    appears as a separate undo step from the route.
    """
    from kicad_parser import copper_text_destination
    name_to_bl, bl_to_name = layer_maps()
    moved = []
    try:
        items = board.get_text()
    except AttributeError:
        return 0
    for item in items:
        layer = getattr(item, "layer", None)
        dest = copper_text_destination(bl_to_name.get(layer, ""))
        if dest and dest in name_to_bl:
            item.layer = name_to_bl[dest]
            moved.append(item)
    if not moved:
        return 0
    handle = board.begin_commit()
    try:
        refused = update_items_checked(board, moved)
        board.push_commit(handle, "Move copper text off copper layers")
        _UNDO_STEPS[0] += 1
    except Exception:
        board.drop_commit(handle)
        raise
    if refused:
        print("WARNING: " + rejection_line(rejection_summary(refused)), flush=True)
    return len(moved) - len(refused)


def move_copper_off_copper(board, move_text=True):
    """The CLI writers' text and graphic relocation on the live board, for a
    tab's apply -- the IPC twin of main's gui_utils.move_copper_off_copper_board:
    net-less copper logos and graphics always (a pad-less logo is no
    obstacle, so the copper just applied could short it; #146), board text
    when the shared "Move copper text" box is on (#2104). Returns
    (text_moved, graphics_moved)."""
    gfx = move_copper_graphics_to_silkscreen(board)
    if gfx:
        print(f"Moved {gfx} copper graphic(s)/logo(s) to silkscreen")
    text = move_copper_text_to_silkscreen(board) if move_text else 0
    if text:
        print(f"Moved {text} text element(s) off copper layers")
    return text, gfx


def move_copper_graphics_to_silkscreen(board) -> int:
    """Move copper graphic shapes (logos/artwork drawn as polys, lines, arcs,
    circles, rects, curves) from F.Cu/B.Cu onto the matching silkscreen layer.

    The IPC analogue of kicad_writer.move_copper_graphics_to_silkscreen and the
    SWIG GUI's gui_utils.move_copper_graphics_to_silkscreen_board (issue #146): a
    net-less copper logo is not modelled as a router obstacle, so plane pours and
    routed copper run straight over it and short against it. Relocating it to
    silkscreen preserves it visually while taking it out of copper. Returns the
    count moved; wrapped in its own commit so it is a separate undo step.

    Mirrors move_copper_text_to_silkscreen but inverts the text filter, so only
    PCB_SHAPE-equivalents (not text) are touched.

    #908 does not apply here, and that is a property of the API rather than a
    decision: `get_shapes()` asks for top-level KOT_PCB_SHAPE items, so a
    footprint's own children are not in the list and a part's land-pattern
    copper -- an SOT89 tab, a PCB antenna, a solder-jumper bridge -- is never
    relocated to silk. The SWIG front walked `fp.GraphicalItems()` and did
    relocate it, which is the defect #908 fixed there by exempting a
    pad-BEARING footprint. If this walk is ever widened to footprint children,
    it must take that exemption with it, through the shared scalar predicate
    `kicad_parser.footprint_copper_is_functional` (pads excluding NPTH) --
    never a second hand-written rule. See the #337/#908 gap note in
    `build_pcb_data_from_board`: this front does not MODEL that copper either,
    so the two halves must be ported together or a part's copper would be
    kept on copper and still invisible to the obstacle map.
    """
    BoardLayer = _ensure_kipy().BoardLayer
    moved = []
    try:
        items = board.get_shapes()
    except AttributeError:
        return 0
    f_cu = BoardLayer.BL_F_Cu
    b_cu = BoardLayer.BL_B_Cu
    f_silk = BoardLayer.BL_F_SilkS
    b_silk = BoardLayer.BL_B_SilkS
    for item in items:
        # Graphic shapes only - skip text (handled by move_copper_text_to_silkscreen).
        if "Text" in type(item).__name__:
            continue
        layer = getattr(item, "layer", None)
        if layer == f_cu:
            item.layer = f_silk
            moved.append(item)
        elif layer == b_cu:
            item.layer = b_silk
            moved.append(item)
    if not moved:
        return 0
    handle = board.begin_commit()
    try:
        refused = update_items_checked(board, moved)
        board.push_commit(handle, "Move copper graphics to silkscreen")
        _UNDO_STEPS[0] += 1
    except Exception:
        board.drop_commit(handle)
        raise
    if refused:
        print("WARNING: " + rejection_line(rejection_summary(refused)), flush=True)
    return len(moved) - len(refused)


def clear_user_layer_graphics(board, layer_name: str) -> int:
    """Remove graphic shapes on a User layer, as its own undo step.

    Used to clear guide/keepout drawings after a successful route so the user
    can draw fresh ones. Returns the count removed. A direct layer-map lookup
    (not layer_id_for) is used so an unmapped name is a no-op rather than
    accidentally clearing F.Cu.
    """
    name_to_bl, _ = layer_maps()
    bl = name_to_bl.get(layer_name)
    if bl is None:
        return 0
    try:
        shapes = list(board.get_shapes())
    except AttributeError:
        return 0
    to_remove = [s for s in shapes if getattr(s, "layer", None) == bl]
    if not to_remove:
        return 0
    handle = board.begin_commit()
    try:
        board.remove_items(to_remove)
        board.push_commit(handle, "KiCadRoutingTools: clear guide/keepout layer")
        _UNDO_STEPS[0] += 1
    except Exception:
        board.drop_commit(handle)
        raise
    return len(to_remove)


def get_selected_net_names(board) -> set:
    """Return the set of net names of items currently selected in KiCad (issue #6).

    Reads the live selection over IPC (tracks, vias, pads, zones) and collects
    each item's net name. Selecting any item that belongs to a net is treated as
    selecting that net for routing. Empty set if nothing relevant is selected, so
    the dialog falls back to its normal behaviour.
    """
    try:
        items = board.get_selection()
    except Exception:
        return set()
    names = set()
    for item in items or []:
        net = getattr(item, "net", None)
        name = getattr(net, "name", None) if net is not None else None
        if name:
            names.add(name)
    return names


# --- Live User-layer graphics read (guide corridors #7 / keepouts #27) ------

def _nm_to_mm(value) -> float:
    """Convert a nanometre integer (kipy's internal unit) to millimetres."""
    try:
        return float(value) / 1_000_000.0
    except (TypeError, ValueError):
        return 0.0


def _vec_xy_mm(v) -> tuple:
    """Read a kipy Vector2 as (x_mm, y_mm), tolerating x_mm/y_mm or nm fields."""
    if v is None:
        return (0.0, 0.0)
    x_mm = getattr(v, "x_mm", None)
    y_mm = getattr(v, "y_mm", None)
    if x_mm is not None and y_mm is not None:
        return (float(x_mm), float(y_mm))
    return (_nm_to_mm(getattr(v, "x", 0)), _nm_to_mm(getattr(v, "y", 0)))


def _polyline_points_mm(polyline) -> list:
    """Read (x_mm, y_mm) point nodes from a kipy PolyLine (arc nodes skipped)."""
    pts = []
    for node in getattr(polyline, "nodes", None) or []:
        try:
            if getattr(node, "has_point", True):
                pts.append(_vec_xy_mm(node.point))
        except Exception:
            continue
    return pts


def _user_layer_shapes(board, layer_name):
    """Return (segments, closed_polys) of graphic shapes on a User layer.

    segments    : list of ((x1,y1),(x2,y2)) line segments in mm
    closed_polys: list of [(x,y), ...] closed polygons/rectangles in mm
    Read live over IPC via board.get_shapes(); empty on any failure.
    """
    name_to_bl, _ = layer_maps()
    bl = name_to_bl.get(layer_name)
    if bl is None:
        return [], []
    try:
        import kipy.board_types as bt
        shapes = list(board.get_shapes())
    except Exception:
        return [], []
    segments, closed = [], []
    for s in shapes:
        if getattr(s, "layer", None) != bl:
            continue
        if isinstance(s, bt.BoardSegment):
            segments.append((_vec_xy_mm(s.start), _vec_xy_mm(s.end)))
        elif isinstance(s, bt.BoardRectangle):
            x1, y1 = _vec_xy_mm(s.top_left)
            x2, y2 = _vec_xy_mm(s.bottom_right)
            closed.append([(x1, y1), (x2, y1), (x2, y2), (x1, y2)])
        elif isinstance(s, bt.BoardPolygon):
            for pwh in getattr(s, "polygons", None) or []:
                pts = _polyline_points_mm(getattr(pwh, "outline", None))
                if len(pts) >= 3:
                    closed.append(pts)
    return segments, closed


def read_guide_paths(board, layer_name: str = "User.1") -> list:
    """Live-read User-layer guide polylines (#7) via kipy.

    Mirrors kicad_parser.parse_guide_paths but from the running board: closed
    polygons become closed GuidePaths; line segments are stitched into chains.
    """
    from kicad_parser import GuidePath, _chain_guide_segments
    segments, closed = _user_layer_shapes(board, layer_name)
    paths = [GuidePath(layer=layer_name, points=pts, is_closed=True)
             for pts in closed if len(pts) >= 2]
    paths.extend(_chain_guide_segments(segments, layer_name))
    return paths


def read_keepout_zones(board, layer_name: str = "User.2") -> list:
    """Live-read User-layer keepout polygons (#27) via kipy (closed shapes only)."""
    from kicad_parser import GuidePath
    _segments, closed = _user_layer_shapes(board, layer_name)
    return [GuidePath(layer=layer_name, points=pts, is_closed=True)
            for pts in closed if len(pts) >= 3]
