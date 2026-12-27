#!/usr/bin/env python3
"""A 3D model that stands in for the file a board names is posed by the part,
never by the offset and rotation written for that other file (model_pose).

A footprint's `(rotate -90 0 90)` belongs to the designer's own file. Another
file of the same name, drawn upright, was tipped over by it: the film showed
the part on its side and the placer read it as too tall.

Everything here is made up in a temp folder: a small KiCad install (a model
library with its footprint library beside it), boards that name models it
does not hold, and the models, as VRML boxes on legs.

  1. A library file of the name: the pose the library's own footprint gives
     it, laid over the board part's pads by number -- turned a quarter,
     turned half, on the back, and with an offset of its own. The board's own
     numbers are gone.
  2. The very file keeps the board's pose: as it is, a `.step` twin beside
     it, the library's folder under another root.
  3. No library footprint: the model is stood on its legs, its lowest point on
     the board, from any way up it was drawn -- the library's own files, which
     are all drawn standing up, by a turn alone.
  4. A model that fits no way is not drawn, is named with the reason, and
     counts as missing.
  5. A model found on the web, with its own axes, for a reference and for a
     footprint that names none.
  6. With kicad-cli: the surface it reads, the height the placer reads off
     the tipped reference, the film's export, and the board's own file that
     lies on its side reported and left alone.

    python3 tests/test_model_pose.py
"""
import contextlib
import io
import os
import re
import shutil
import sys
import tempfile

import numpy as np

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(TESTS_DIR)
for sub in ('py_router', 'py_placer', 'movie3d'):
    sys.path.insert(0, os.path.join(ROOT, sub))

import model_export                                            # noqa: E402
import model_pose                                              # noqa: E402

TIPPED = '(offset (xyz 0 0 0.5)) (scale (xyz 1 1 1)) (rotate (xyz -90 0 90))'
FLAT = '(offset (xyz 0 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0))'
#: a part of three legs, two of them on one side: (pad, x, y) with y down
LEGS = (('1', -1.0, -0.95), ('2', -1.0, 0.95), ('3', 1.0, 0.0))
TALL = 1.1
failures = []


def check(label, ok, detail=''):
    print(f"  [{'ok' if ok else 'FAIL'}] {label}{(': ' + str(detail)) if detail and not ok else ''}")
    if not ok:
        failures.append(label)


def boxes(legs=LEGS, tall=TALL):
    """The part as boxes (x0, y0, z0, x1, y1, z1), y up: a body held off the
    board by its legs."""
    out = [(-0.65, -1.45, 0.1, 0.65, 1.45, tall)]
    for _n, x, y in legs:
        out.append((min(x, 0) - .2, -y - .2, 0., max(x, 0) + .2, -y + .2, .15))
    return out


def triangles(bs):
    out = []
    for b in bs:
        c = [[(b[3 * i], b[3 * j + 1], b[3 * k + 2]) for k in (0, 1)] for i in (0, 1) for j in (0, 1)]
        v = [p for pair in c for p in pair]             # x, y, z slowest to fastest
        for q in ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)):
            out += [[v[q[0]], v[q[1]], v[q[2]]], [v[q[0]], v[q[2]], v[q[3]]]]
    return np.array(out, float)


def points(bs, turn=None, shift=(0, 0, 0)):
    p = model_pose.sample(triangles(bs))
    return (p + shift) @ (np.eye(3) if turn is None else turn).T


def vrml(bs, turn=None, shift=(0, 0, 0)):
    """A VRML model of the boxes; KiCad reads its unit as 0.1 inch."""
    t = (triangles(bs) + shift) @ (np.eye(3) if turn is None else turn).T / 2.54
    pts = ' '.join('%g %g %g,' % tuple(p) for p in t.reshape(-1, 3))
    idx = ' '.join(f'{3 * i} {3 * i + 1} {3 * i + 2} -1' for i in range(len(t)))
    return ('#VRML V2.0 utf8\nShape { appearance Appearance { material Material { diffuseColor 0.2 0.2 0.2 } }\n'
            f'geometry IndexedFaceSet {{ solid FALSE coord Coordinate {{ point [ {pts} ] }} coordIndex [ {idx} ] }} }}\n')


def footprint(ref, model, legs=LEGS, at='50 50', layer='F.Cu', extra=''):
    mask = layer.replace('Cu', 'Fab')
    pads = ' '.join(f'(pad "{n}" smd rect (at {x} {y}{" " + at.split()[2] if len(at.split()) > 2 else ""}) '
                    f'(size 1 0.7) (layers "{layer}"))' for n, x, y in legs)
    return (f'(footprint "lib:PART" (layer "{layer}") (at {at}) '
            f'(property "Reference" "{ref}" (at 0 0) (layer "F.SilkS")) '
            f'(fp_rect (start -1.3 -1.5) (end 1.3 1.5) (layer "{mask}")) {pads} {model}{extra})')


def board(*fps):
    return ('(kicad_pcb (version 20240108) (generator "t") (general (thickness 1.6)) (paper "A4") '
            '(layers (0 "F.Cu" signal) (31 "B.Cu" signal) (44 "Edge.Cuts" user)) (net 0 "") '
            '(gr_rect (start 0 0) (end 100 100) (stroke (width 0.1) (type default)) (fill none) (layer "Edge.Cuts")) '
            + ' '.join(fps) + ')')


def model(path, numbers=TIPPED):
    return f'(model "{path}" {numbers})'


def on_pads(pts, text):
    """Do the model's points, as `text`'s one model block places them, stand
    upright on the pads of `text`'s one footprint, pad 1's leg on pad 1?"""
    fp = text[text.index('(footprint'):]
    pose = model_pose.read_pose(fp[fp.index('(model '):])
    q = model_pose.placed(pts, pose)
    shape = model_pose.part_shape(fp)
    return (abs(q[:, 2].min()) < 0.02 and abs(q[:, 2].max() - TALL) < 0.02
            and model_pose._Plan(shape).served(q) == 1. and model_pose.misfit(q, shape) == ''), pose


def main():
    tmp = tempfile.mkdtemp(prefix='t_pose_')
    try:
        lib = os.path.join(tmp, 'kicad', '3dmodels')
        folder = os.path.join(lib, 'Package_X.3dshapes')
        mods = os.path.join(tmp, 'kicad', 'footprints', 'Package_X.pretty')
        proj = os.path.join(tmp, 'proj')
        for d in (folder, mods, proj):
            os.makedirs(d)
        # the library draws its own part with pad 1 at another corner, off its origin
        lib_legs = [(n, -x + 0.5, -y) for n, x, y in LEGS]
        drawn = (boxes(), model_pose._turn(180), (-0.5, 0, 0))
        lib_pts = points(*drawn)
        for name in ('PART', 'LONE', 'HUGE'):
            with open(os.path.join(folder, name + '.wrl'), 'w') as f:
                f.write(vrml(*drawn))
        in_lib = os.path.join(folder, 'PART.wrl').replace('\\', '/')
        with open(os.path.join(mods, 'PART.kicad_mod'), 'w') as f:
            f.write(footprint('REF**', model('${KICAD10_3DMODEL_DIR}/Package_X.3dshapes/PART.step', FLAT),
                              legs=lib_legs, at='0 0').replace('(at 0 0)', '', 1))
        dirs = {'KIPRJMOD': proj, 'KISYS3DMOD': lib}

        def staged(text, found=None, read=None):
            return model_export.stage_models(
                text, dirs, proj, found=found,
                read=read or (lambda p: (None, 'not to be read here')))

        print('1. a library file of the name')
        quarter = [(n, y, -x) for n, x, y in LEGS]              # the legs a quarter round
        for label, kw in (('as the board draws it', {}),
                          ('turned a quarter', {'legs': quarter}),
                          ('numbered from the other end', {'legs': [(n, -x, -y) for n, x, y in LEGS]}),
                          ('on the back', {'layer': 'B.Cu', 'legs': [(n, x, -y) for n, x, y in LEGS]}),
                          ('on a part at 90 degrees', {'at': '50 50 90'})):
            text = board(footprint('Q1', model('${KISYS3DMOD}/PART.step'), **kw))
            s = staged(text)
            ok, pose = on_pads(lib_pts, s.text)
            check(label, ok and s.counts['named'] == 1 and s.named == ['Q1'] and not s.missing
                  and f'(model "{in_lib}"' in s.text, (pose, s[1:]))
        turns = [model_pose.read_pose(t[t.index('(model '):]).rotate for t in (
            staged(board(footprint('Q1', model('${KISYS3DMOD}/PART.step'), legs=lg))).text
            for lg in (LEGS, [(n, -x, -y) for n, x, y in LEGS]))]
        check('pin 1 tells one end from the other', abs(abs(turns[0][2] - turns[1][2]) - 180) < .01, turns)

        print('2. the very file keeps the pose the board gives it')
        own = os.path.join(proj, 'mine')
        os.makedirs(own)
        for n in ('OWN.wrl', 'TWIN.step'):
            open(os.path.join(own, n), 'w').close()
        for label, ref in (('its own file', '${KIPRJMOD}/mine/OWN.wrl'),
                           ('a twin beside it', '${KIPRJMOD}/mine/TWIN.wrl'),
                           ("the library's folder under another root", 'C:/old/Package_X.3dshapes/PART.wrl'),
                           ("the same, KiCad 5's alias", ':KISYS3DMOD:Package_X.3dshapes/PART.wrl')):
            s = staged(board(footprint('Q1', model(ref))))
            check(label, TIPPED in s.text and not s.named and not s.missing, s[1:])

        web = os.path.join(proj, 'web.wrl')
        side = model_pose.rotation((90, 0, 0))
        with open(web, 'w') as f:
            f.write(vrml(boxes(), side))
        found = {'gone': {'status': 'found', 'file': web, 'match': 'exact'},
                 'fp-part': {'status': 'found', 'file': web, 'match': 'equivalent'}}
        print('3. no library footprint: stood on its legs')
        for label, turn in (('drawn upright', np.eye(3)), ('drawn on its side', model_pose.rotation((90, 0, 0))),
                            ('drawn on its end', model_pose.rotation((0, 90, 0))),
                            ('drawn upside down', model_pose.rotation((180, 0, 0)))):
            pts = points(boxes(), turn, (7, -3, 2))
            s = staged(board(footprint('Q1', model('${KISYS3DMOD}/GONE.step'))), found=found, read=lambda p: (pts, ''))
            ok, pose = on_pads(pts, s.text)
            check(label, ok and s.found == ['Q1'], (pose, s[1:]))
        pts = points(boxes(), model_pose._turn(90), (7, -3, 2))
        s = staged(board(footprint('Q1', model('${KISYS3DMOD}/LONE.step'))), read=lambda p: (pts, ''))
        ok, pose = on_pads(pts, s.text)
        check('a library file is drawn upright: only turned', ok and s.named == ['Q1']
              and pose.rotate[:2] == (0, 0), (pose, s[1:]))

        print('4. a model that fits no way')
        big = points([(-9, -9, 0, 9, 9, 12)])
        ref = '${KISYS3DMOD}/HUGE.step'
        s = staged(board(footprint('Q1', model(ref))), read=lambda p: (big, ''))
        check('it is not drawn, and counts as missing',
              s.missing == [ref] and not s.named and f'(model "{ref}"' in s.text, s[1:])
        check('the reason is given', [r['ref'] for r in s.refused] == ['Q1']
              and 'reaches far past' in s.refused[0]['why'], s.refused)
        s = staged(board(footprint('Q1', model(ref))), read=lambda p: (None, 'kicad-cli cannot read the model'))
        check('nor is one that cannot be read', s.missing == [ref]
              and s.refused[0]['why'] == 'kicad-cli cannot read the model', s[1:])

        print('5. a model found on the web')
        pts = points(boxes(), side)
        for label, m in (('for a reference', model('${KISYS3DMOD}/GONE.step')), ('for a footprint that names none', '')):
            s = staged(board(footprint('Q1', m)), found=found, read=lambda p: (pts, ''))
            ok, pose = on_pads(pts, s.text)
            check(label, ok and s.found == ['Q1'] and not s.missing, (pose, s[1:]))

        print('6. with kicad-cli')
        cli, why = model_export.resolve_cli()
        if not cli:
            print(f'  [skip] {why}')
        else:
            env = {'XDG_CACHE_HOME': os.path.join(tmp, 'cache'), 'KISYS3DMOD': lib, 'KICAD10_3DMODEL_DIR': lib}
            kept = {k: os.environ.get(k) for k in env}
            os.environ.update(env)
            try:
                got, why = model_export.model_points(web, cli)
                check("a file's surface, in its own axes and in mm", got is not None
                      and np.allclose([got.min(0), got.max(0)], [pts.min(0), pts.max(0)], atol=.02),
                      why or [got.min(0), got.max(0), pts.min(0), pts.max(0)])
                bad = os.path.join(proj, 'bad.step')
                with open(bad, 'w') as f:
                    f.write('ISO-10303-21;\n')
                check('a file it cannot read', model_export.model_points(bad, cli)
                      == (None, 'kicad-cli cannot read the model'), model_export.model_points(bad, cli))

                from kicad_parser import parse_kicad_pcb
                from placement import heights
                import find_models
                import models
                lying = os.path.join(own, 'OWN.wrl')
                with open(lying, 'w') as f:
                    f.write(vrml(boxes()))
                text = board(footprint('Q1', model('${KISYS3DMOD}/PART.step')),
                             footprint('Q2', model('${KISYS3DMOD}/PART.step'), at='70 40 180', legs=quarter),
                             footprint('Q3', model('${KIPRJMOD}/mine/OWN.wrl'), at='30 70'),
                             *(footprint(f'Q{n}', model('${KIPRJMOD}/mine/OWN.wrl', FLAT), at=f'{10 * n} 30')
                               for n in range(4, 8)))
                refs = [f'Q{n}' for n in range(1, 8)]
                path = os.path.join(proj, 'b.kicad_pcb')
                with open(path, 'w') as f:
                    f.write(text)
                with contextlib.redirect_stdout(io.StringIO()):
                    pcb = parse_kicad_pcb(path)
                    top = heights.for_board(pcb, path).top
                # (rotate -90 0 90) and 0.5 mm up would read 1.45 + 0.5 mm
                check('the height the placer reads is the part standing up',
                      all(abs(top[r][0] - TALL) < .03 for r in ('Q1', 'Q2', 'Q4')), top)
                was, find_models.load_index = find_models.load_index, lambda *a: {}
                try:
                    info, why = models.export(text, proj, refs,
                                              cache=os.path.join(tmp, 'glb'))
                finally:
                    find_models.load_index = was
                check('the film draws every part', info and info['matched'] == refs, why)
                check("the board's own file lying on its side is said, and only that one",
                      info and list(info['off']) == ['Q3'] and re.search(r'mm into the board', info['off']['Q3']),
                      info and info['off'])
            finally:
                for k, v in kept.items():
                    os.environ.pop(k) if v is None else os.environ.__setitem__(k, v)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    if failures:
        print(f'FAILED: {failures}')
        return 1
    print('PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
