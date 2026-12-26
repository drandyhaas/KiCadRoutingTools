#!/usr/bin/env python3
"""The parts' real 3D models for the 3D movie: one GLB from kicad-cli, cached.

Ported from the removed py_router/stage3d/scene.py (`export_glb`,
`stage_models`) and py_router/kicad_iso_render.py (`resolve_cli`,
`model_dirs`), both still on `main` (#1081, #887).

kicad-cli exports the board's parts (no board body) as one GLB, each part a
node named by its bare reference, at the pose the exported board gives it.
The page re-poses a node by `F(now) * F(export)^-1`, which needs no knowledge
of the model's own offset (stage3d's measurement: an F.Cu part node is
`Ry(rot)`, a B.Cu one `Ry(rot) Rx(180)`).

Two traps stage3d measured are handled in py_router/model_export.py (shared
with the placer's part heights), not left to the viewer: KiCad
10 ships only `.step` models while old boards reference `.wrl`, and an
unresolved model is dropped SILENTLY -- so the board is staged with each
reference made absolute, a missing `.wrl` pointed at its `.step` twin, and a
still-missing one looked up by file name in the library, and failing that
the model the make-3d-movie skill found on the web for it (find_models.py),
either stood on the part by its legs and pads (py_router/model_pose.py);
`matched` says how many parts got a model. One that fits the part no way, or
that kicad-cli cannot read (it would fail the whole export), is left out
(`refused`): its part is a box.

The export is cached in movie3d/cache/<key>/ (gitignored), keyed by the
staged board text and kicad-cli's version, so a re-render does not export
again.
"""
import hashlib
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'py_router'))
from model_export import (GLB_TIMEOUT_S, _cli_version, _glb_node_names,  # noqa: E402,F401
                          _library_index, _share_dirs, glb_parts, model_dirs, model_points,
                          resolve_cli, stage_models)
CACHE = os.path.join(HERE, 'cache')


def _export_glb(cli, text, glb):
    """kicad-cli exports the parts of board `text` to `glb`: '' when it
    did, else why not."""
    tmp = tempfile.mkdtemp(prefix='movie3d_glb_')
    try:
        staged = os.path.join(tmp, 'board.kicad_pcb')
        with open(staged, 'w', encoding='utf-8') as f:
            f.write(text)
        argv = [cli, 'pcb', 'export', 'glb', '--no-dnp', '--subst-models',
                '--no-board-body', '-f', '-o', glb, staged]
        try:
            r = subprocess.run(argv, capture_output=True, text=True, encoding='utf-8',
                               errors='replace', timeout=GLB_TIMEOUT_S)
        except subprocess.TimeoutExpired:
            return f'kicad-cli pcb export glb took over {GLB_TIMEOUT_S} s'
        if r.returncode != 0 or not os.path.isfile(glb):
            blob = (r.stderr or r.stdout or '').strip()
            return (f'kicad-cli pcb export glb exited {r.returncode}'
                    + (': ' + blob.splitlines()[0][:160] if blob else ''))
        return ''
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


def _own_faults(glb, text, refs, stood_in):
    """{ref: what is wrong with it} for the parts whose model is the board's
    own file, at the board's own pose, and does not stand on its pads
    (`model_pose.misfit`): said, and drawn as the board has it -- a connector
    may hang over the edge, a socket under the board, on purpose. `text` is
    the board `glb` was exported from, `stood_in` the parts drawn from
    another file."""
    import numpy as np
    import model_pose
    from kicad_parser import footprint_at_match, iter_footprint_blocks
    with open(glb, 'rb') as f:
        tris, _norms, roots = glb_parts(f.read(), set(refs))
    rows, faces = [], {}
    for _s, _e, fp, _raw, ref in iter_footprint_blocks(text):
        at = footprint_at_match(fp)
        i = fp.find('(model ')
        if ref not in tris or not at or i < 0:
            continue
        back = bool(re.search(r'\(layer\s+"?B\.Cu', fp.split('(pad', 1)[0]))
        # the face the part stands on: its node less its model's own offset
        up = -1. if back else 1.
        faces.setdefault(back, []).append(roots[ref][1, 3] * 1000. - up * model_pose.read_pose(fp[i:]).offset[2])
        rows.append((ref, fp, back, float(at.group(1)), float(at.group(2)), float(at.group(3) or 0.)))
    out, known = {}, {}
    for ref, fp, back, x, y, deg in rows:
        if ref in stood_in:
            continue
        # one footprint with one model says it for every part that has both
        same = (re.sub(r'\s+', ' ', fp[fp.find('(model '):]), model_pose.part_shape(fp))
        if same not in known:
            t = tris[ref] * 1000.                       # glTF: metres, y up, z down the board
            a = math.radians(deg)
            dx, dy = t[..., 0] - x, t[..., 2] - y
            up = -1. if back else 1.
            q = np.stack([dx * math.cos(a) - dy * math.sin(a),
                          -up * (dx * math.sin(a) + dy * math.cos(a)),
                          up * (t[..., 1] - float(np.median(faces[back])))], -1)
            known[same] = model_pose.misfit(model_pose.sample(q), same[1])
        if known[same]:
            out[ref] = known[same]
    return out


def export(board_text, board_dir, refs, cli=None, cache=CACHE):
    """`(info, why)`: the parts' models as one GLB, or (None, why).

    `board_text` is the board the poses were read from; `board_dir` the
    ORIGINAL board's directory (KIPRJMOD and relative paths resolve there);
    `refs` the references the movie draws. A model nothing installed
    resolves is drawn from the one recorded in find_models' cache, when the
    make-3d-movie skill found one. `info` = {'path', 'matched': [refs with a
    model], 'found': [refs drawn from a found model], 'missing': [model
    references still missing], 'refused': [{'ref', 'model', 'why'}: a file
    that would have stood in for the part's model and does not fit it, or
    kicad-cli cannot read: the part is a box], 'off': {ref: why} for the
    board's own models that do not stand on their pads, 'cached': bool,
    'note'}."""
    import find_models
    cli, why = resolve_cli(cli)
    if not cli:
        return None, why
    dirs = model_dirs(cli, board_dir)
    staged = stage_models(board_text, dirs, board_dir, found=find_models.load_index(),
                          read=lambda path: model_points(path, cli))
    text, counts = staged.text, staged.counts
    # the staged text names a found model by its path only, so a model `add`
    # replaced would otherwise be drawn from the export of the one before it
    stamps = ''.join(f'\0{p}:{os.path.getsize(p)}:{os.path.getmtime(p)}'
                     for p in sorted(set(re.findall(r'\(model\s+"([^"]+)"', text)))
                     if p.startswith(find_models.FOUND) and os.path.isfile(p))
    key = hashlib.sha1((text + '\0' + _cli_version(cli) + stamps).encode('utf-8')).hexdigest()[:16]
    out_dir = os.path.join(cache, key)
    glb = os.path.join(out_dir, 'parts.glb')
    meta = os.path.join(out_dir, 'export.json')
    note = ', '.join(s for s in (f"{counts['embedded']} embedded in the board"
                                 if counts['embedded'] else '',
                                 f"{counts['twin']} .wrl -> .step" if counts['twin'] else '',
                                 f"{counts['named']} found by file name" if counts['named'] else '',
                                 f"{counts['found']} looked up with find_models" if counts['found'] else '')
                     if s)
    cached = os.path.isfile(glb) and os.path.isfile(meta)
    if cached:
        with open(meta, encoding='utf-8') as f:
            got = json.load(f)
    else:
        os.makedirs(out_dir, exist_ok=True)
        failed = _export_glb(cli, text, glb)
        if failed:
            return None, failed
        got = {'names': sorted(set(_glb_node_names(glb))), 'cli': cli,
               'off': _own_faults(glb, text, refs, set(staged.named + staged.found))}
        with open(meta, 'w', encoding='utf-8') as f:
            json.dump(got, f)
    names = set(got['names'])
    # a duplicate reference's later blocks are keyed `REF~2`... by the parser,
    # while kicad-cli names every node by the bare reference
    matched = sorted(r for r in refs if r.split('~')[0] in names)
    return {'path': glb, 'matched': matched, 'found': sorted(r for r in staged.found if r in matched),
            'missing': sorted(set(staged.missing)), 'refused': staged.refused, 'off': got['off'],
            'cached': cached, 'note': note}, ''
