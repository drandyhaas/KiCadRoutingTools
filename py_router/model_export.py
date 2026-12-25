"""Models for a board's parts: resolve each footprint's 3D model reference to a
file, and have kicad-cli export the parts as one GLB.

Shared by the 3D movie (movie3d/models.py) and the placer's part heights
(py_placer/placement/heights.py). Two traps are handled here: KiCad 10 ships
only `.step` models while old boards reference `.wrl`, and kicad-cli drops an
unresolved model SILENTLY -- so a board is staged with each reference made
absolute, a missing `.wrl` pointed at its `.step` twin, and a still-missing
one looked up by file name in the library (and, for the movie only, the model
the make-3d-movie skill found on the web, `found`). Such a stand-in has axes
of its own, so its pose is read off the part (`model_pose`), never taken from
the reference it stands in for. A model embedded in the board file
(`kicad-embed://`) is the board's own and is left as it is.
"""
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import tempfile
from typing import NamedTuple

#: kicad-cli's GLB export, measured at 3-6 s on a 60-part board: a hang guard.
GLB_TIMEOUT_S = 300
_MODEL_DIR_VARS = ('KISYS3DMOD', 'KICAD6_3DMODEL_DIR', 'KICAD7_3DMODEL_DIR',
                   'KICAD8_3DMODEL_DIR', 'KICAD9_3DMODEL_DIR', 'KICAD10_3DMODEL_DIR')
_MAC_CLI = '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli'
_MODEL_RE = re.compile(r'(\(model\s+")([^"]+)(")')
#: a model KiCad 10 keeps inside the board file: `kicad-embed://NAME`, NAME
#: one of the `(embedded_files (file (name NAME) ...))` the board or the
#: footprint carries (#1639)
EMBED_SCHEME = 'kicad-embed://'
_EMBEDDED_RE = re.compile(r'\(file\s*\(name\s+"([^"]*)"\)')
TWIN_EXTS = ('.step', '.STEP', '.stp', '.STP')
#: how `stage_models` names a part whose footprint names no model at all:
#: this prefix and the footprint's library name
NO_MODEL = 'no model: '


def resolve_cli(explicit=None):
    """`(path, why)`: --kicad-cli, else $KICAD_CLI, else the repo's own
    resolver (kicad_oracle.find_kicad_cli), else the macOS app bundle, else
    `kicad-cli` on PATH."""
    for cand in (explicit, os.environ.get('KICAD_CLI')):
        if cand:
            return (cand, '') if os.path.isfile(cand) else (None, f'{cand!r} is not a file')
    try:
        from kicad_oracle import find_kicad_cli
        try:
            cli = find_kicad_cli(warn=False)
        except TypeError:
            cli = find_kicad_cli()
        if cli:
            return cli, ''
    except Exception:                                          # noqa: BLE001
        pass
    if os.path.isfile(_MAC_CLI):
        return _MAC_CLI, ''
    cli = shutil.which('kicad-cli')
    return (cli, '') if cli else (None, 'no kicad-cli (set $KICAD_CLI or --kicad-cli)')


def _share_dirs(cli):
    bindir = os.path.dirname(os.path.abspath(cli))
    prefix = os.path.dirname(bindir)
    cands = [os.path.join(prefix, 'share', 'kicad', '3dmodels'),
             os.path.join(prefix, 'SharedSupport', '3dmodels'),
             os.path.join(prefix, '3dmodels')]
    return [c for c in cands if os.path.isdir(c)]


def model_dirs(cli, board_dir):
    """What each `${...}` in a model path stands for: an environment variable
    of that name wins (as in KiCad), else the install's own 3dmodels tree;
    KIPRJMOD is the board's directory."""
    dirs = {'KIPRJMOD': board_dir}
    tree = (_share_dirs(cli) or [None])[0]
    for var in _MODEL_DIR_VARS:
        env = os.environ.get(var)
        if env and os.path.isdir(env):
            dirs[var] = env
        elif tree:
            dirs[var] = tree
    if os.environ.get('KICAD_USER_DIR'):
        dirs['KICAD_USER_DIR'] = os.environ['KICAD_USER_DIR']
    return dirs


def _resolve(path, dirs):
    return re.sub(r'\$\{(\w+)\}|\$\((\w+)\)',
                  lambda m: dirs.get(m.group(1) or m.group(2), m.group(0)), path)


_INDEX = {}


def _library_index(dirs):
    roots = sorted({v for k, v in dirs.items() if k != 'KIPRJMOD' and v and os.path.isdir(v)})
    key = tuple(roots)
    if key not in _INDEX:
        idx = {}
        for root in roots:
            for d, _sub, files in os.walk(root):
                for fn in files:
                    stem, ext = os.path.splitext(fn)
                    if ext.lower() in ('.step', '.stp', '.wrl', '.vrml'):
                        idx.setdefault(stem.lower(), []).append(os.path.join(d, fn))
        for v in idx.values():
            v.sort()
        _INDEX[key] = idx
    return _INDEX[key]


def _folder(path):
    """The library folder a model path names, `:VAR:folder/file` included."""
    return os.path.basename(os.path.dirname(re.sub(r'[\\:]', '/', path))).lower()


def _by_name(path, dirs):
    """`(file, how)`: the installed library file of `path`'s name, 'library'
    when it is in the folder `path` names as well -- the very file, its
    library reached by another root -- else 'named', a stand-in."""
    stem = os.path.splitext(os.path.basename(path.replace('\\', '/')))[0]
    hits = _library_index(dirs).get(stem.lower()) or []
    for how, some in (('library', [h for h in hits if _folder(h) == _folder(path)]),
                      ('named', hits)):
        for ext in ('.step', '.stp', '.wrl', '.vrml'):
            for h in some:
                if h.lower().endswith(ext):
                    return h, how
    return None, None


def embedded_names(text):
    """The file names TEXT's `(embedded_files ...)` blocks hold, any type."""
    return set(_EMBEDDED_RE.findall(text))


def board_embedded_names(board_text):
    """The files embedded at the board's own level -- the `(embedded_files)`
    outside every footprint block -- which a footprint's `kicad-embed://`
    reference also resolves to: KiCad's resolver reads the footprint's
    files, then the board's."""
    from kicad_parser import iter_footprint_blocks
    rest, last = [], 0
    for start, end, _fp, _raw, _key in iter_footprint_blocks(board_text):
        rest.append(board_text[last:start])
        last = end
    rest.append(board_text[last:])
    return embedded_names(''.join(rest))


def _locate(path, dirs, board_dir, embedded=()):
    """The file model reference `path` names, made absolute; else its
    `.step` twin; else a library file of its name (`_by_name`). Returns
    (file, how), or (None, None). A `kicad-embed://NAME` whose NAME is in `embedded` (the
    files the board and the footprint carry) is the board's own model,
    returned as it is with how 'embedded' (#1639): kicad-cli reads it from
    the file, so nothing is looked up and nothing replaces it. One with no
    such file is missing like any other reference, and a library file of
    its name may stand in."""
    if path.startswith(EMBED_SCHEME) and path[len(EMBED_SCHEME):] in embedded:
        return path, 'embedded'
    real = _resolve(path, dirs)
    if board_dir and not os.path.isabs(real) and '${' not in real:
        real = os.path.normpath(os.path.join(board_dir, real))
    if os.path.isfile(real):
        return real, 'as is'
    if path.lower().endswith(('.wrl', '.vrml')):
        stem = os.path.splitext(real)[0]
        for ext in TWIN_EXTS:
            if os.path.isfile(stem + ext):
                return stem + ext, 'twin'
    return _by_name(path, dirs)


def _hidden(fp_text, at):
    """True when the model block starting at `at` is hidden (`hide` or
    `(hide yes)`): kicad-cli draws none, so nothing is looked for."""
    depth, i = 0, at
    while i < len(fp_text):
        c = fp_text[i]
        depth += (c == '(') - (c == ')')
        i += 1
        if depth == 0:
            break
    return bool(re.search(r'\(model\s+"[^"]*"\s+hide\b|\(hide\s+yes\)', fp_text[at:i]))


def _assembled(fp_text):
    """Whether a footprint block with no model is a part the board carries:
    a copper pad, and not DNP, board-only, or left out of the position files
    or the BOM (a test pad, a solder jumper, a printed antenna, a logo) --
    record._not_assembled's rule, read off the text."""
    # a pad number is quoted, or bare in the older spelling KiCad still reads (#1290)
    if not re.search(r'\(pad\s+(?:"[^"]*"|[^\s()"]+)\s+(smd|thru_hole)\b', fp_text):
        return False
    if re.search(r'\(attr\b[^)]*\b(board_only|exclude_from_pos_files|exclude_from_bom|dnp)\b',
                 fp_text):
        return False
    return not re.search(r'\(dnp\s+yes\)', fp_text)


def model_points(path, cli=None):
    """`(points, why)`: a model file's surface in its own axes, mm, as points
    (`model_pose.sample`), or (None, why it has none). Read through kicad-cli,
    so with its units and its idea of the file's axes: a board of one part
    that carries the model at no offset and no turn, exported once for each
    file and kept in ~/.cache/krt_models."""
    import numpy as np
    import model_pose
    cli, why = resolve_cli(cli)
    if not cli:
        return None, why
    path = path.replace('\\', '/')
    st, prog = os.stat(path), os.stat(cli)
    key = hashlib.sha1(f'{path}\0{st.st_size}\0{st.st_mtime_ns}\0{cli}\0{prog.st_mtime_ns}'
                       .encode('utf-8')).hexdigest()[:20]
    kept = os.path.join(os.environ.get('XDG_CACHE_HOME') or os.path.expanduser('~/.cache'),
                        'krt_models', key + '.npy')
    unread = 'kicad-cli cannot read the model'
    if os.path.isfile(kept):
        p = np.load(kept)
        return (p, '') if len(p) else (None, unread)
    tmp = tempfile.mkdtemp(prefix='krt_model_')
    try:
        board, glb = os.path.join(tmp, 'm.kicad_pcb'), os.path.join(tmp, 'm.glb')
        none = model_pose.Pose((0, 0, 0), (1, 1, 1), (0, 0, 0))
        with open(board, 'w', encoding='utf-8') as f:
            f.write('(kicad_pcb (version 20240108) (generator "krt") (general (thickness 1.6)) '
                    '(paper "A4") (layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user)) '
                    '(net 0 "") (footprint "m" (layer "F.Cu") (at 100 100) (property "Reference" "M" '
                    f'(at 0 0 0) (layer "F.SilkS")) {none.sexpr(path)}))')
        try:
            subprocess.run([cli, 'pcb', 'export', 'glb', '--subst-models', '--no-board-body', '-f',
                            '-o', glb, board], capture_output=True, timeout=GLB_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            return None, f'kicad-cli took over {GLB_TIMEOUT_S} s to read the model'
        tris, _norms, roots = {}, {}, {}
        if os.path.isfile(glb):
            with open(glb, 'rb') as f:
                tris, _norms, roots = glb_parts(f.read(), {'M'})
        p = np.zeros((0, 3))
        if 'M' in tris:         # glTF: metres, y up, z down the board
            t = (tris['M'] - roots['M'][:3, 3]) * 1000.
            p = model_pose.sample(np.stack([t[..., 0], -t[..., 2], t[..., 1]], -1))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(os.path.dirname(kept), exist_ok=True)
    part = f'{kept}.{os.getpid()}.npy'
    np.save(part, p)
    os.replace(part, kept)
    return (p, '') if len(p) else (None, unread)


def _stand_in(path, shape, read):
    """`(pose, why)`: how the model file at `path`, not the one the board
    names, stands on the part `shape` (`model_pose`); (None, why) when it
    does not."""
    import model_pose
    pose = model_pose.library_pose(path, shape)
    if pose:
        return pose, ''
    points, why = read(path)
    if points is None:
        return None, why
    pose = model_pose.fitted_pose(points, shape, upright=_folder(path).endswith('.3dshapes'))
    if pose is None:
        return None, 'the part has no pad for it to stand on'
    why = model_pose.misfit(model_pose.placed(points, pose), shape)
    return (None, why) if why else (pose, '')


class Staged(NamedTuple):
    """`stage_models`' answer. `counts`: {'twin', 'named', 'found',
    'embedded'}; `missing`: the shown references nothing resolves, and
    `NO_MODEL` + the footprint name of each part that names none; `named` and
    `found`: the parts drawn from a stand-in, of the library and of the web;
    `refused`: [{'ref', 'model', 'why'}], the stand-ins that fit no way."""
    text: str
    counts: dict
    missing: list
    named: list
    found: list
    refused: list


def stage_models(board_text, dirs, board_dir, found=None, read=model_points):
    """Every model reference made absolute, a missing `.wrl` pointed at an
    existing `.step` twin, and a reference still missing found by its file
    name in the library dirs -- else, with `found` (find_models' index),
    the model an AI agent found for it, one per footprint (an exact match
    before an equivalent: a footprint naming two models that are both
    missing must not get both). A part whose footprint names no model at all
    takes the one recorded for its footprint's name (`find_models.
    footprint_key`). A `kicad-embed://` model the board file carries is kept
    as it is and counted `embedded` (#1639): it is neither missing nor
    replaced by a found one.

    The very file the board names keeps the pose the board gives it: that
    file as it is, its `.step` twin beside it, an embedded one, and the
    library's own file reached by another root. A file that stands in for it
    -- found by name in another folder, or on the web -- gets the pose the
    part itself gives it (`model_pose`): its axes are its own. One that fits
    the part no way is not drawn (`refused`) and counts as missing.
    `read(path)` gives a model's surface (`model_points`). Returns `Staged`."""
    from kicad_parser import _block_end, iter_footprint_blocks
    import model_pose
    if found is not None:
        import find_models
    counts = {'twin': 0, 'named': 0, 'found': 0, 'embedded': 0}
    board_embedded = (board_embedded_names(board_text) if EMBED_SCHEME in board_text
                      else set())
    missing, named, found_refs, refused, poses, out, last = [], [], [], [], {}, [], 0

    def stand_in(path, fp):
        shape = model_pose.part_shape(fp)
        if (path, shape) not in poses:
            poses[path, shape] = _stand_in(path, shape, read)
        return poses[path, shape]

    for start, end, fp, raw, key in iter_footprint_blocks(board_text):
        subs, pending, no = [], [], []
        embedded = (board_embedded | embedded_names(fp)) if EMBED_SCHEME in fp else ()
        for m in _MODEL_RE.finditer(fp):
            if _hidden(fp, m.start()):
                continue
            real, how = _locate(m.group(2), dirs, board_dir, embedded)
            pose = None
            if how == 'named':
                pose, why = stand_in(real, fp)
                if not pose:
                    no.append({'ref': key, 'model': real, 'why': why})
                    real = None
            if real:
                if how in counts:
                    counts[how] += 1
                if how == 'named':
                    named.append(key)
                subs.append((m, real, pose))
            else:
                pending.append(m)
        if found is not None and pending and not subs:
            cands = [(m, find_models.model_key(m.group(2))) for m in pending]
            cands = [(m, find_models.found_file(k, index=found), found[k].get('match') != 'exact')
                     for m, k in cands if find_models.found_file(k, index=found)]
            for m, f, _equivalent in sorted(cands, key=lambda c: c[2]):
                pose, why = stand_in(f, fp)
                if pose:
                    subs.append((m, f, pose))
                    counts['found'] += 1
                    found_refs.append(key)
                    break
                no.append({'ref': key, 'model': f, 'why': why})
        if not subs:
            missing += [m.group(2) for m in pending]
        # a part whose footprint names no model at all is missing one too
        add = None
        if not _MODEL_RE.search(fp) and _assembled(fp):
            m = re.match(r'\(footprint\s+"([^"]*)"', fp)
            name = m.group(1) if m else ''
            f = (find_models.found_file(find_models.footprint_key(name), index=found)
                 if found is not None else None)
            pose, why = stand_in(f, fp) if f else (None, '')
            if pose:
                add = pose.sexpr(f.replace('\\', '/'))
                counts['found'] += 1
                found_refs.append(key)
            else:
                missing.append(NO_MODEL + name)
                if f:
                    no.append({'ref': key, 'model': f, 'why': why})
        if not subs and not add:
            refused += no
        out.append(board_text[last:start])
        pos = 0
        for m, real, pose in sorted(subs, key=lambda s: s[0].start()):
            real = real.replace('\\', '/')
            out.append(fp[pos:m.start()])
            if pose:
                out.append(pose.sexpr(real))
                pos = _block_end(fp, m.start())
            else:
                out.append(m.group(1) + real + m.group(3))
                pos = m.end()
        tail = fp[pos:]
        if add:
            tail = tail[:-1].rstrip() + f'\n\t\t{add}\n\t)'
        out.append(tail)
        last = end
    out.append(board_text[last:])
    return Staged(''.join(out), counts, missing, named, found_refs, refused)


def _glb_node_names(glb_path):
    with open(glb_path, 'rb') as f:
        magic, _ver, _len = struct.unpack('<III', f.read(12))
        if magic != 0x46546C67:
            return []
        clen, _ctype = struct.unpack('<II', f.read(8))
        doc = json.loads(f.read(clen))
    return [n.get('name', '') for n in doc.get('nodes', [])]


def glb_parts(data, refs):
    """({ref: (n, 3, 3) world triangles}, {ref: (n, 3) their unit normals,
    world frame}, {ref: world matrix of its node}). A triangle's normal is
    its vertices' mean where the mesh gives them, else its winding's."""
    import numpy as np
    if len(data) < 20 or struct.unpack('<I', data[:4])[0] != 0x46546C67:
        return {}, {}, {}
    jl = struct.unpack('<I', data[12:16])[0]
    g = json.loads(data[20:20 + jl])
    off = 20 + jl
    bin_ = b''
    if off + 8 <= len(data):
        bl = struct.unpack('<I', data[off:off + 4])[0]
        bin_ = data[off + 8:off + 8 + bl]
    ct = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
    nc = {'SCALAR': 1, 'VEC3': 3}

    def acc(i):
        a = g['accessors'][i]
        bv = g['bufferViews'][a['bufferView']]
        dt = np.dtype(ct[a['componentType']]).newbyteorder('<')
        n = nc[a['type']]
        start = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = bv.get('byteStride', 0)
        if stride and stride != dt.itemsize * n:
            arr = np.ndarray((a['count'], n), dt, bin_, start, (stride, dt.itemsize))
        else:
            arr = np.frombuffer(bin_, dt, a['count'] * n, start).reshape(a['count'], n)
        return np.array(arr, dtype=np.float64 if dt.kind == 'f' else np.int64)

    def local(n):
        if 'matrix' in n:
            return np.array(n['matrix'], float).reshape(4, 4).T
        x, y, z, w = n.get('rotation', [0, 0, 0, 1])
        s = n.get('scale', [1, 1, 1])
        t = n.get('translation', [0, 0, 0])
        r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        m = np.eye(4)
        m[:3, :3] = r * np.array(s)
        m[:3, 3] = t
        return m

    tris, norms, roots = {}, {}, {}
    stack = [(i, np.eye(4), None) for i in g['scenes'][g.get('scene', 0)]['nodes']]
    while stack:
        i, m, own = stack.pop()
        node = g['nodes'][i]
        w = m @ local(node)
        name = node.get('name')
        # kicad-cli names a part's node by its bare reference; a duplicate
        # reference's later blocks cannot be told apart, so only the first
        if own is None and name in refs and name not in roots:
            own = name
            roots[name] = w
        if 'mesh' in node and own:
            for prim in g['meshes'][node['mesh']]['primitives']:
                if prim.get('mode', 4) != 4:
                    continue
                v = acc(prim['attributes']['POSITION'])
                v = (w[:3, :3] @ v.T).T + w[:3, 3]
                idx = (acc(prim['indices']).reshape(-1) if 'indices' in prim
                       else np.arange(len(v)))
                idx = idx[:len(idx) // 3 * 3].reshape(-1, 3)
                t = v[idx]
                if 'NORMAL' in prim['attributes']:
                    nv = acc(prim['attributes']['NORMAL'])
                    nv = (np.linalg.inv(w[:3, :3]).T @ nv.T).T
                    n = nv[idx].mean(1)
                else:
                    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
                    if np.linalg.det(w[:3, :3]) < 0:
                        n = -n
                n = n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
                tris.setdefault(own, []).append(t)
                norms.setdefault(own, []).append(n)
        for ch in node.get('children', []):
            stack.append((ch, w, own))
    return ({r: np.concatenate(v) for r, v in tris.items()},
            {r: np.concatenate(v) for r, v in norms.items()}, roots)


def _cli_version(cli):
    try:
        return subprocess.run([cli, 'version'], capture_output=True, text=True,
                              timeout=60).stdout.strip()
    except Exception:                                          # noqa: BLE001
        return '?'
