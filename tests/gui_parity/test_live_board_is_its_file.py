#!/usr/bin/env python3
"""ipc-migration: what the plugin reads from an open KiCad is what the file
KiCad saves of that board says, in every field.

The plugin's steps go by the board as the API gives it (build_pcb_data_from_board,
the kipy builder), the command line's by the file (parse_kicad_pcb). A field one of
the two leaves out, or reads otherwise, makes the same step lay other copper: slots
read as round holes, half-hole pads read as whole ones, a pad's own thermal values.
main holds its two readers together by gates that build the board with pcbnew
(test_pad_loader_parity and its kin), which this branch's builder cannot take. So
here each board of kicad_files/ is opened in a REAL KiCad (the api-server lane),
read there, saved as a copy by it, and every field of parts, pads, tracks, vias,
pours and the board compared.

What is let pass are two spellings of one thing (`SAME`), each with its reason.

    KRT_IPC_API_SERVER=<KiCad 11>/kicad-cli python3 -X utf8 tests/gui_parity/test_live_board_is_its_file.py [board.kicad_pcb ...]

Exit 77 beside the stand-in of fake_ipc_board.py: that one reads the file itself.
"""
import collections
import contextlib
import dataclasses
import glob
import io
import os
import shutil
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'tests'), HERE]


def plain(v):
    """V to a tenth of a micrometre, lists as tuples"""
    if isinstance(v, float):
        return round(v, 4) + 0.0
    if isinstance(v, (list, tuple)):
        return tuple(plain(x) for x in v)
    return {k: plain(x) for k, x in v.items()} if isinstance(v, dict) else v


def fields(o, skip=()):
    return {f.name: plain(getattr(o, f.name)) for f in dataclasses.fields(o)
            if f.name not in skip and not callable(getattr(o, f.name))}


def near(a, b, mm=0.01):
    """A and B, numbers or nested lists of them, within MM"""
    if isinstance(a, tuple) and isinstance(b, tuple):
        return len(a) == len(b) and all(near(x, y, mm) for x, y in zip(a, b))
    return a == b or all(isinstance(x, (int, float)) for x in (a, b)) and abs(a - b) <= mm


def box(polygons):
    xs, ys = ([p[i] for ring in polygons for p in ring] for i in (0, 1))
    return (min(xs), min(ys), max(xs), max(ys)) if xs else ()


def corners(ring):
    return sorted(set(ring or ()))


#: field: (are these the same, with the two items they are of) -- the two spellings of one thing
SAME = {
    # a ring begins at another corner, or names its first one twice
    'board.board_outline': lambda a, b, x, y: corners(a) == corners(b),
    'board.board_outlines': lambda a, b, x, y: sorted(map(corners, a)) == sorted(map(corners, b)),
    'track.graphic_ring': lambda a, b, x, y: corners(a) == corners(b),
    # KiCad's list is in an order of its own
    'board.keepouts': lambda a, b, x, y: sorted(map(repr, a)) == sorted(map(repr, b)),
    # an area is stated in the file only where islands go by their area; KiCad names its stock value for the others
    'zone.island_area_min': lambda a, b, x, y: x.island_removal_mode != 2,
    # a drawn pad's round corners come as chords from the API, as arcs' own points from the file
    'pad.polygons': lambda a, b, x, y: near(box(a), box(b)),
    'pad.copper_box': lambda a, b, x, y: near(a, b),
    'pad.size_x': lambda a, b, x, y: near(a, b),
    'pad.size_y': lambda a, b, x, y: near(a, b),
    # a pad of another shape keeps a corner ratio nobody reads
    'pad.roundrect_rratio': lambda a, b, x, y: x.shape != 'roundrect',
    # a part without a reference has a hidden, empty text for it in KiCad and none in the file
    'footprint.ref_label': lambda a, b, x, y: not (y.reference or '').strip() or y.reference.startswith('#'),
}


def compare(live, file):
    """{field: [(where, open board, file)]} of what differs, and how many items were compared"""
    diff, seen = collections.defaultdict(list), collections.Counter()
    names = {id(live): {i: n.name for i, n in live.nets.items()}, id(file): {i: n.name for i, n in file.nets.items()}}

    def item(kind, where, x, y, skip=('net_id',)):
        seen[kind] += 1
        a, b = fields(x, skip), fields(y, skip)
        for f, v in a.items():
            if v != b.get(f) and not SAME.get(f'{kind}.{f}', lambda *_a: False)(v, b.get(f), x, y):
                diff[f'{kind}.{f}'].append((where, v, b.get(f)))

    def alike(kind, of, key, skip):
        a, b = ({}, {})
        for side, pcb in ((a, live), (b, file)):
            for it in of(pcb):
                side.setdefault(key(it, names[id(pcb)].get(it.net_id)), []).append(it)
        for k in {**a, **b}:
            if len(a.get(k, ())) != len(b.get(k, ())):
                diff[f'{kind}: on one side only'].append((k, len(a.get(k, ())), len(b.get(k, ()))))
                continue
            for x, y in zip(*(sorted(s[k], key=lambda it: str(getattr(it, 'uuid', ''))) for s in (a, b))):
                item(kind, k, x, y, skip)
    # (by their own ids: which of two parts with one reference is "~2" goes by the order of the list)
    parts, theirs = ({f.uuid or k: f for k, f in pcb.footprints.items()} for pcb in (live, file))
    for k in {**parts, **theirs}:
        x, y = parts.get(k), theirs.get(k)
        if x is None or y is None or len(x.pads) != len(y.pads):
            diff['footprint: on one side only, or with other pads'].append((k, x and x.reference, y and y.reference))
            continue
        item('footprint', y.reference, x, y, ('pads', 'reference'))
        for p, q in zip(x.pads, y.pads):
            item('pad', f'{y.reference}.{q.pad_number}', p, q, ('net_id', 'component_ref'))
    r = lambda *v: tuple(round(n, 3) for n in v)                                                    # noqa: E731
    ends = lambda s: sorted((r(s.start_x, s.start_y), r(s.end_x, s.end_y)))                          # noqa: E731
    alike('track', lambda p: p.segments, lambda s, n: (*ends(s), s.layer, round(s.width, 4), n, bool(s.graphic)),
          ('net_id', 'start_x', 'start_y', 'end_x', 'end_y', 'start_x_str', 'start_y_str', 'end_x_str', 'end_y_str'))
    alike('via', lambda p: p.vias, lambda v, n: (r(v.x, v.y), n), ('net_id',))
    alike('zone', lambda p: p.zones, lambda z, n: (z.net_name, z.layer, r(*box([z.polygon]))), ('net_id',))
    item('board', 'the board', live.board_info, file.board_info, ('layers',))
    return diff, seen


def main():
    if not os.environ.get('KRT_IPC_API_SERVER'):
        print('SKIP: needs a real KiCad behind the board (run_api_server_lane.py): the stand-in reads the file itself')
        return 77
    import fake_ipc_board
    import kicad_parser
    from run_utils import corpus_boards
    boards = sys.argv[1:] or corpus_boards() or sorted(glob.glob(os.path.join(REPO, 'kicad_files', '*.kicad_pcb')))
    os.environ['KRT_IPC_LIVE_AUTOSAVE'] = '0'
    failed, total = [], collections.Counter()
    for src in boards:
        name = os.path.basename(src)
        d = tempfile.mkdtemp(prefix='live_is_file_')
        path, copy = os.path.join(d, name), os.path.join(d, 'copy', name)
        os.makedirs(os.path.dirname(copy))
        for ext in ('.kicad_pcb', '.kicad_pro', '.kicad_dru'):
            if os.path.isfile(src[:-10] + ext):
                shutil.copy(src[:-10] + ext, path[:-10] + ext)
        with contextlib.redirect_stdout(io.StringIO()):
            board = fake_ipc_board.install(path)
            live = kicad_parser.build_pcb_data_from_board(board)
            board._board.save_as(copy, overwrite=True, include_project=False)
            if os.path.isfile(path[:-10] + '.kicad_pro'):
                shutil.copy(path[:-10] + '.kicad_pro', copy[:-10] + '.kicad_pro')
            diff, seen = compare(live, kicad_parser.parse_kicad_pcb(copy))
        total += seen
        print(f"  {'ok  ' if not diff else 'FAIL'}  {name}: {', '.join(f'{n} {k}s' for k, n in seen.items() if k != 'board')}")
        for k, v in sorted(diff.items()):
            print(f'          {k}: {len(v)}, as {str(v[0])[:400]}')
        failed += [name] * bool(diff)
    # (a comparison of nothing would pass too)
    if not sys.argv[1:] and not all(total[k] for k in ('footprint', 'pad', 'track', 'via', 'zone', 'board')):
        failed.append(f'nothing to compare: {dict(total)}')
    print(f"\n{'PASS' if not failed else 'FAIL'}: {len(boards)} board(s), {dict(total)}" + (f'; differ: {failed}' if failed else ''))
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
