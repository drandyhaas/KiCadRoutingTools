"""Where the ``kicad_routing_tools`` records live, and which copy a reader gets.

THE RECORDS. Everything this repo carries down a chain beside the DRC floors
sits in one namespace: ``fab_floor_origin`` (ad7f24de), ``protected_nets`` and
``net_impedance`` (#521), ``pour_served_pads`` (#678),
``same_net_pad_clearance`` (#581), ``class_clearance_relaxed`` (#1160),
``pad_override_min_clearance`` (#1369), ``via_ring_hole_clearance`` (#1914,
the hole clearance the via descent ladder preferred a ring for, under the
rule a writeback left), ``saved_severities`` (#856),
``route_laps`` (#1807, the improvement gate's record of recent net trades),
``qfn_lattice_parts`` (the parts qfn_fanout's lattice method laid, which a later
fanout step lays no more) and ``power_roles`` / ``net_current_ma`` (the
analyze-power-nets skill's classification, which the route step judges a power
net's pads by). The CLI keeps it in the sibling ``.kicad_pro``
under ``"kicad_routing_tools"``, and every chain step carries the project.

WHY A SECOND HOME. KiCad's own project save rewrites the ``.kicad_pro`` from
the copy it loaded when the board was opened. Measured on KiCad 10.0.0: a
board loaded, its project then given a ``kicad_routing_tools`` record on disk,
then saved through pcbnew, came back WITHOUT the record. So whatever the GUI
writes into the project mid-session -- the origin, protected nets, impedance
specs, pour promises -- is gone after the user's next save, and a later CLI
step baselines on what is left: the ad7f24de silence, reached from the GUI.

The board itself is the one in-memory home pcbnew saves. ``BOARD::
SetProperties`` persists into the ``.kicad_pcb`` as a top-level
``(property "kicad_routing_tools" "<json>")`` (written after ``(setup ...)``),
reloads with the board, and survives the project rewrite -- measured the same
way. The project's text variables, the other candidate, live on a PROJECT
object SWIG does not wrap. So the GUI keeps the whole namespace on the board
as well as in the project, and every reader takes the newer of the two.

KICAD 10.0.7 AND LATER (#1906) replace a board's properties with its
project's text variables before every ``SaveBoard`` (``BOARD::
SynchronizeProperties``), so a pcbnew save drops the board copy, from the
file and from memory. Every save THIS repo's code makes goes through
:func:`save_board`, which writes the record back to both
(:func:`write_board_namespace` for the file). The user's own save in KiCad
does not, and on those versions loses the board copy as it loses the
project's in-session records.

THE IPC PLUGIN has no board of pcbnew's. It writes the project file and gives
KiCad the namespace as that text variable (``kicad_ipc_adapter.
keep_live_records``). KiCad writes it into the project whenever it writes the
project, where it counts as the project's copy, and onto the board at each
save. A project that has one gets every later revision there too
(:func:`stamp_revision`), or the next save would put the older one on the board.

WHICH COPY WINS. Each copy carries ``records_rev``. A writer starts from the
winning copy and stores it with ``records_rev + 1``; the newer copy wins, a
tie goes to the project (the two then hold the same content), and a project
with no namespace at all loses to a board copy that has one. So: after a GUI
step and a KiCad save, the board's copy wins (the project was rewritten from
what KiCad loaded); after a CLI step the project wins (its writer bumped past
the board copy the output ``.kicad_pcb`` carried from its input); a project
nothing ever wrote a revision into reads as before.

Nothing here imports pcbnew. The board functions take any object with
``GetFileName`` / ``GetProperties`` / ``SetProperties``, and fall back to an
in-memory copy for one without the property calls.
"""
import hashlib
import json
import os
import re
import time

NAMESPACE = "kicad_routing_tools"
REV_KEY = "records_rev"
BOARD_PROPERTY = "kicad_routing_tools"

# A depth-1 board property: KiCad 10 indents it one tab, KiCad 6-9 two spaces.
# Footprint properties sit deeper and never carry this name.
_PROP_RE = re.compile(
    r'^(?:\t| {2})\(property\s+"' + re.escape(BOARD_PROPERTY)
    + r'"\s+"((?:[^"\\]|\\.)*)"\s*\)', re.M)


def _stamp(path):
    try:
        st = os.stat(path)
    except (OSError, ValueError, TypeError):
        return None
    return (st.st_mtime_ns, st.st_size, st.st_ino)


# A stamp younger than this cannot vouch for the content (#2051): two
# same-size writes inside one timestamp tick (NTFS updates mtime on a ~16 ms
# clock, FAT on 2 s) leave (mtime, size, inode) unchanged, and an in-place
# rewrite keeps the inode. An entry cached while its file was this young also
# keeps the content's digest and is reused only while the digest still
# matches -- git's "racily clean" rule.
_RACY_NS = 2_000_000_000


def _racy(stamp) -> bool:
    return stamp is not None and time.time_ns() - stamp[0] < _RACY_NS


def _digest(path):
    try:
        with open(path, 'rb') as f:
            return hashlib.blake2b(f.read(), digest_size=16).digest()
    except OSError:
        return None


def _cache_get(cache, path, stamp):
    """The cached namespace for ``path`` at ``stamp``, or the miss marker."""
    hit = cache.get(path)
    if hit is None or hit[0] != stamp:
        return _MISS
    if hit[2] is not None:
        if _digest(path) != hit[2]:
            return _MISS
        if not _racy(stamp):
            # verified, and the stamp is now old enough to vouch on its own
            cache[path] = (stamp, hit[1], None)
    return hit[1]


def _racy_digest(path, stamp):
    """The digest to cache with an entry: taken BEFORE the content is read,
    so a write landing between the two leaves a digest that no longer
    matches, never a stale namespace under the new content's digest."""
    return _digest(path) if _racy(stamp) else None


_MISS = object()


def kicad_unescape(s: str) -> str:
    """A KiCad s-expression string's content: ``\\"`` and ``\\\\`` as KiCad
    writes them, ``\\n`` / ``\\r`` / ``\\t`` as the characters."""
    out, i = [], 0
    while i < len(s):
        c = s[i]
        if c == '\\' and i + 1 < len(s):
            n = s[i + 1]
            out.append({'n': '\n', 'r': '\r', 't': '\t'}.get(n, n))
            i += 2
        else:
            out.append(c)
            i += 1
    return ''.join(out)


def kicad_escape(s: str) -> str:
    """The inverse of :func:`kicad_unescape`, as KiCad quotes a string."""
    return (s.replace('\\', '\\\\').replace('"', '\\"')
            .replace('\n', '\\n').replace('\r', '\\r'))


def board_property_sexpr(ns: dict) -> str:
    """The ``(property ...)`` node KiCad writes for ``ns`` -- for fixtures
    that must not need pcbnew to put a board copy on a file."""
    return f'(property "{BOARD_PROPERTY}" "{kicad_escape(as_text(ns))}")'


def revision(ns) -> int:
    try:
        return int((ns or {}).get(REV_KEY) or 0)
    except (TypeError, ValueError):
        return 0


def _projects_own(proj) -> dict:
    """The namespace of a project's JSON: under its own key, or the newer one
    KiCad has written as a text variable (the IPC plugin's)."""
    mine = proj.get(NAMESPACE)
    try:
        variable = json.loads(proj['text_variables'][BOARD_PROPERTY])
    except (KeyError, TypeError, ValueError):
        variable = None
    return _pick(mine, variable)


def _pick(ns_pro, ns_board):
    """The winning copy (see the module docstring)."""
    ns_pro = ns_pro if isinstance(ns_pro, dict) else {}
    if not isinstance(ns_board, dict) or not ns_board:
        return ns_pro
    rp, rb = revision(ns_pro), revision(ns_board)
    if rb > rp or (rb == rp and not ns_pro):
        return ns_board
    return ns_pro


_BOARD_CACHE: dict = {}
_PRO_CACHE: dict = {}


def board_namespace(pcb_path: str):
    """The namespace stored on the board FILE (its top-level property), or
    None. Cached by the file's stamp: the readers ask per obstacle-map build
    and per record, and the .kicad_pcb is the large file."""
    if not pcb_path:
        return None
    stamp = _stamp(pcb_path)
    hit = _cache_get(_BOARD_CACHE, pcb_path, stamp)
    if hit is not _MISS:
        return hit
    dig = _racy_digest(pcb_path, stamp)
    ns = None
    if stamp is not None:
        try:
            with open(pcb_path, 'r', encoding='utf-8', errors='replace') as f:
                text = f.read()
            m = _PROP_RE.search(text)
            if m:
                v = json.loads(kicad_unescape(m.group(1)))
                ns = v if isinstance(v, dict) else None
        except (OSError, ValueError):
            ns = None
    _BOARD_CACHE[pcb_path] = (stamp, ns, dig)
    return ns


def project_namespace(pro_path: str) -> dict:
    """The namespace in a ``.kicad_pro`` (``{}`` when absent/unreadable),
    cached by the file's stamp."""
    if not pro_path:
        return {}
    stamp = _stamp(pro_path)
    hit = _cache_get(_PRO_CACHE, pro_path, stamp)
    if hit is not _MISS:
        return hit
    dig = _racy_digest(pro_path, stamp)
    ns = {}
    if stamp is not None:
        try:
            with open(pro_path, 'r', encoding='utf-8') as f:
                ns = _projects_own(json.load(f) or {})
        except (OSError, ValueError, AttributeError):
            ns = {}
    _PRO_CACHE[pro_path] = (stamp, ns, dig)
    return ns


def _paths(path: str):
    base = os.path.splitext(path)[0]
    return base + '.kicad_pcb', base + '.kicad_pro'


def effective_namespace(path: str) -> dict:
    """THE reader: the records for the board at ``path`` (a ``.kicad_pcb`` or
    ``.kicad_pro`` path) -- the newer of the project's copy and the board
    file's. A copy: mutating it changes nothing on disk."""
    if not path:
        return {}
    pcb, pro = _paths(path)
    return json.loads(json.dumps(_pick(project_namespace(pro),
                                       board_namespace(pcb))))


def load_project(pro_path: str) -> dict:
    """``json.load`` of a ``.kicad_pro`` whose namespace is the EFFECTIVE one
    (the board file's copy when that is newer), for a writer to modify and
    store with :func:`stamp_revision`. Raises like ``json.load``."""
    with open(pro_path, 'r', encoding='utf-8') as f:
        proj = json.load(f)
    pcb, _pro = _paths(pro_path)
    win = _pick(_projects_own(proj), board_namespace(pcb))
    if win and win is not proj.get(NAMESPACE):
        proj[NAMESPACE] = json.loads(json.dumps(win))
    return proj


def stamp_revision(proj: dict) -> None:
    """Before a writer stores ``proj``: the namespace's revision becomes one
    past the copy it started from, so it outranks the board copy the file
    beside it may still carry. A project with no namespace is left alone."""
    ns = proj.get(NAMESPACE)
    if isinstance(ns, dict) and ns:
        ns[REV_KEY] = revision(ns) + 1
        variables = proj.get('text_variables')
        if isinstance(variables, dict) and BOARD_PROPERTY in variables:
            variables[BOARD_PROPERTY] = as_text(ns)


def as_text(ns: dict) -> str:
    """``ns`` as the board's property and the project's text variable hold it."""
    return json.dumps(ns, sort_keys=True, separators=(',', ':'))


# --- the LIVE board (the GUI) -------------------------------------------------

#: Board copies for an object with no property calls (a test stand-in, or a
#: pcbnew without SetProperties), by its file or identity.
_FALLBACK: dict = {}


def _board_key(board) -> str:
    try:
        path = board.GetFileName() or ""
    except Exception:                                           # noqa: BLE001
        path = ""
    return os.path.normcase(os.path.abspath(path)) if path else f"id:{id(board)}"


def live_board_namespace(board):
    """The namespace on the LIVE board (its in-memory property), or None."""
    try:
        props = board.GetProperties()
    except Exception:                                           # noqa: BLE001
        return _FALLBACK.get(_board_key(board))
    try:
        for k, v in props.items():
            if str(k) == BOARD_PROPERTY:
                ns = json.loads(str(v))
                return ns if isinstance(ns, dict) else None
    except Exception:                                           # noqa: BLE001
        return None
    return None


def set_live_board_namespace(board, ns: dict) -> None:
    """Store ``ns`` on the live board, where pcbnew's next save persists it."""
    text = as_text(ns)
    try:
        props = board.GetProperties()
        props[BOARD_PROPERTY] = text
        board.SetProperties(props)
    except Exception:                                           # noqa: BLE001
        _FALLBACK[_board_key(board)] = json.loads(text)


def _board_pro(board) -> str:
    try:
        path = board.GetFileName() or ""
    except Exception:                                           # noqa: BLE001
        path = ""
    return os.path.splitext(path)[0] + '.kicad_pro' if path else ""


def live_namespace(board) -> dict:
    """The records for a LIVE board: the newer of its project's copy on disk
    and its in-memory copy (which is newer than the board file's: it is what
    the next save writes). A copy."""
    return json.loads(json.dumps(_pick(project_namespace(_board_pro(board)),
                                       live_board_namespace(board))))


def write_live_namespace(board, ns: dict) -> None:
    """Store ``ns`` (one revision past what it was read from) on the live
    board, and into its project file when it has one -- where an in-session
    CLI step or a later read sees it before any save."""
    ns = json.loads(json.dumps(ns))
    ns[REV_KEY] = revision(ns) + 1
    pro = _board_pro(board)
    if pro and os.path.isfile(pro):
        try:
            with open(pro, 'r', encoding='utf-8') as f:
                proj = json.load(f)
            proj[NAMESPACE] = ns
            tmp = pro + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(proj, f, indent=2)
                f.write('\n')
            os.replace(tmp, pro)
        except Exception:                                       # noqa: BLE001
            pass
    set_live_board_namespace(board, ns)


def update_live_namespace(board, update) -> bool:
    """Apply ``update(ns) -> changed`` to the live board's records and store
    them when it changed anything. The GUI's one write path."""
    ns = live_namespace(board)
    if not update(ns):
        return False
    write_live_namespace(board, ns)
    return True


# --- the board FILE, after a pcbnew save (#1906) ------------------------------

# A depth-1 (setup ...) node, the one KiCad writes the board properties after.
_SETUP_RE = re.compile(r'^(\t| {2})\(setup\b', re.M)


def _node_end(text: str, i: int) -> int:
    """The index just past the s-expression opening at ``text[i]`` ('('),
    reading KiCad strings (``"..."``, backslash escapes) as atoms; -1 when it
    does not close."""
    depth, n, in_str = 0, len(text), False
    while i < n:
        c = text[i]
        if in_str:
            if c == '\\':
                i += 2
                continue
            if c == '"':
                in_str = False
        elif c == '"':
            in_str = True
        elif c == '(':
            depth += 1
        elif c == ')':
            depth -= 1
            if depth == 0:
                return i + 1
        i += 1
    return -1


def write_board_namespace(pcb_path: str, ns: dict) -> bool:
    """Put ``ns`` on the board FILE at ``pcb_path`` as its top-level
    ``(property "kicad_routing_tools" ...)``, as pcbnew writes it: replacing
    the one there, else right after ``(setup ...)``, else last in the board.
    The rest of the file is kept byte for byte. True when the file changed;
    False when it already carried ``ns`` or could not be read or written."""
    try:
        with open(pcb_path, 'r', encoding='utf-8', newline='') as f:
            text = f.read()
    except OSError:
        return False
    node = board_property_sexpr(ns)
    m = _PROP_RE.search(text)
    if m:
        at = m.start() + len(m.group(0)) - len(m.group(0).lstrip(' \t'))
        new = text[:at] + node + text[m.end():]
    else:
        s = _SETUP_RE.search(text)
        end = _node_end(text, s.start(1) + len(s.group(1))) if s else -1
        if end > 0:
            new = text[:end] + '\n' + s.group(1) + node + text[end:]
        else:
            close = text.rstrip().rfind(')')
            if not text.lstrip().startswith('(kicad_pcb') or close < 0:
                return False
            indent = '\t' if '\n\t(' in text else '  '
            head = text[:close].rstrip()
            new = head + '\n' + indent + node + '\n' + text[close:]
    if new == text:
        return False
    tmp = pcb_path + '.records.tmp'
    try:
        with open(tmp, 'w', encoding='utf-8', newline='') as f:
            f.write(new)
        os.replace(tmp, pcb_path)
    except OSError:
        try:
            os.remove(tmp)
        except OSError:
            pass
        return False
    return True


def save_board(save, path: str, board, **kwargs):
    """``save(path, board, **kwargs)`` -- ``pcbnew.SaveBoard``, passed in so
    nothing here imports pcbnew -- with the board's record kept on the board
    FILE and on the live board (#1906). Every save of a board THIS repo's code
    makes goes through here.

    KiCad 10.0.7 and later synchronise a board's properties to its project's
    text variables before every ``SaveBoard`` (``BOARD::
    SynchronizeProperties``, which REPLACES the properties), so the record
    the GUI keeps on the board was dropped from the file it saved, and from
    the board in memory. What the board held before the save is written back
    to both, which is what KiCad before 10.0.7 saved. The user's own save in
    KiCad (Ctrl+S) does not come here and is not covered. Returns what
    ``save`` returned; raises what it raised, before touching anything."""
    before = live_board_namespace(board)
    out = save(path, board, **kwargs)
    if before:
        if live_board_namespace(board) != before:
            set_live_board_namespace(board, before)
        if board_namespace(path) != before:
            write_board_namespace(path, before)
    return out


def mirror_project_to_live_board(board) -> bool:
    """After a FILE writer (fix_project_for_output) wrote the live board's
    project in-process: put what it wrote on the board too, or the user's
    next save drops it. True when the board copy changed."""
    ns = live_namespace(board)
    if not ns or ns == (live_board_namespace(board) or {}):
        return False
    set_live_board_namespace(board, ns)
    return True
