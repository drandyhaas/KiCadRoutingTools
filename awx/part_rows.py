"""part_rows.py -- A ROW OF SMALL PARTS SHOWN AS ONE FOOTPRINT to the group's model of a bus's ends (lattice_group): the coupling capacitors, series
resistors, diodes a bus's lanes end on (route_bus.small_rows), one pad each on one line. Together they are what a connector is, two rows of pins -- the
pads the lanes come to, and the parts' other pads behind them -- and the lattice that lays a connector's lanes (lattice_array.RowArray) lays theirs.

The view is a board like the one read, with one footprint in the row's place: a name of its own (first-last along the line), its pads named PART:PAD. It
lives inside the group's model alone, made at each parse of the board (`shown`): what the model writes names the real parts again (`parts`, `part_of`),
and every step after reads them as they stand."""
import collections
import copy
import dataclasses
import math


@dataclasses.dataclass
class Row:
    """a row: its `name`, its parts along the line `refs`, {part: the number of its pad on the line}, the face of the row the lanes come to straight (N E S W: away
    from the parts' other pads)"""
    name: str
    refs: list
    pads: dict
    out: str


def rows_of(pcb, ends):
    """[Row] of the small parts among `ends` {part: the number of its pad the bus ends on}: two copper pads on the surface, on one layer, straight behind one
    another; the parts whose such pads stand on one line, on one layer, with the other pad on the same side of it. One that stands alone is no row"""
    got = collections.defaultdict(list)
    for ref, num in ends.items():
        fp = pcb.footprints.get(ref)
        cu = [p for p in fp.pads if p.pad_type != 'np_thru_hole' and any(L.endswith('.Cu') for L in p.layers)] if fp is not None else ()
        on = {tuple(L for L in p.layers if L.endswith('.Cu')) for p in cu}
        if len(cu) != 2 or len(on) != 1 or len(next(iter(on))) != 1 or any(p.drill or abs(p.rect_rotation or 0.0) > 1e-6 for p in cu) \
                or sum(p.pad_number == num for p in cu) != 1:
            continue
        a, b = sorted(cu, key=lambda p: p.pad_number != num)
        out = away(a, b)
        if out is None:
            continue
        got[next(iter(on)), out, round(a.global_x if out in 'WE' else a.global_y, 2)].append((a.global_y if out in 'WE' else a.global_x, ref))
    rows = []
    for (_on, out, _line), ps in sorted(got.items()):
        refs = [r for _at, r in sorted(ps)]
        if len(refs) > 1:
            rows.append(Row(f'{refs[0]}-{refs[-1]}', refs, {r: ends[r] for r in refs}, out))
    return rows


def away(a, b):
    """the way (N E S W) from pad `b` of a part to its pad `a`; None where the part stands askew"""
    dx, dy = a.global_x - b.global_x, a.global_y - b.global_y
    if min(abs(dx), abs(dy)) > 0.02 or max(abs(dx), abs(dy)) < 0.02:
        return None
    return ('E' if dx > 0 else 'W') if abs(dx) > abs(dy) else ('S' if dy > 0 else 'N')


def geometry(row, pads):
    """`row`'s pads as lattice_array.qfn_geometry says a connector's: the lanes' pads one face, the others the face across -- read off the pads, for a capture's
    own board may stand turned"""
    mine = [p.pad_number == f'{p.part}:{row.pads[p.part]}' for p in pads]
    a, b = (next(p for p, m in zip(pads, mine) if p.part == row.refs[0] and m == k) for k in (True, False))
    out, back = away(a, b), away(b, a)
    faces = {out: [p for p, m in zip(pads, mine) if m], back: [p for p, m in zip(pads, mine) if not m]}
    faces = {f: sorted(v, key=lambda p: (p.global_x, p.global_y)) for f, v in faces.items()}
    ax = 0 if out in 'NS' else 1
    at, size = lambda p: (p.global_x, p.global_y), lambda p: (p.size_x, p.size_y)         # noqa: E731
    c = tuple((min(at(p)[k] for p in pads) + max(at(p)[k] for p in pads)) / 2 for k in (0, 1))
    v = sorted(at(p)[ax] for p in faces[out])
    pitch = min(b - a for a, b in zip(v, v[1:]) if b - a > 0.02)
    off = {f: [(abs(at(p)[1 - ax] - c[1 - ax]), size(p)[1 - ax] / 2) for p in ps] for f, ps in faces.items()}
    return {'c': c, 'faces': faces, 'inside': [], 'pitch': (pitch, pitch), 'r0': {f: max(a + h for a, h in v_) for f, v_ in off.items()},
            'r_in': {f: min(a - h for a, h in v_) for f, v_ in off.items()}, 'ep': None}


def faces_of(pcb, ends):
    """{part: the layer} of the parts among `ends` {part: [its pads the bus ends on]} WITH ROWS ON BOTH FACES OF THE BOARD -- a card edge, its fingers
    on the one straight over those on the other -- whose lanes all end on one of them: that face is the part to the lattices, whose points hold one pin
    each and whose pins stand on one layer. (Lanes on both: the part is left as it is)"""
    got = {}
    for ref, pads in ends.items():
        fp = pcb.footprints.get(ref)
        on = collections.Counter(q for q in map(face, fp.pads if fp is not None else ()) if q)
        its = {face(p) for p in pads}
        if len(on) > 1 and min(on.values()) > 1 and len(its) == 1 and None not in its:
            got[ref] = its.pop()
    return got


def face(p):
    """the one copper layer surface pad `p` stands on, None where it has none or more"""
    cu = [L for L in p.layers if L.endswith('.Cu')]
    return cu[0] if len(cu) == 1 and cu[0] != '*.Cu' and not p.drill else None


def split(pcb, faces):
    """`pcb` with each part of `faces` {part: layer} two footprints: its pads on that layer under its own name, the others under it and `other` (`pcb`
    itself is left as it is)"""
    if not faces:
        return pcb
    out = copy.copy(pcb)
    out.footprints, new = dict(pcb.footprints), {}
    for ref, layer in faces.items():
        fp = pcb.footprints[ref]
        a, b = copy.copy(fp), copy.copy(fp)
        a.pads, b.pads, b.reference = [p for p in fp.pads if face(p) == layer], [], other(ref)
        for p in fp.pads:
            if face(p) != layer:
                q = new[id(p)] = copy.copy(p)
                q.part, q.component_ref = ref, b.reference
                b.pads.append(q)
        out.footprints[ref], out.footprints[b.reference] = a, b
    return _renewed(pcb, out, new)


def other(ref):
    """the name the view gives the other face of part `ref`"""
    return f'{ref}~far'


def shown(pcb, rows):
    """`pcb` with each of `rows` one footprint (`pcb` itself is left as it is)"""
    if not rows:
        return pcb
    out = copy.copy(pcb)
    out.footprints, new = dict(pcb.footprints), {}
    for row in rows:
        fps = [out.footprints.pop(r) for r in row.refs]
        one = copy.copy(fps[0])
        one.reference, one.pads = row.name, []
        for fp in fps:
            for p in fp.pads:
                q = new[id(p)] = copy.copy(p)
                q.part, q.component_ref, q.pad_number = fp.reference, row.name, f'{fp.reference}:{p.pad_number}'
                one.pads.append(q)
        one.x, one.y = (sum(getattr(fp, k) for fp in fps) / len(fps) for k in ('x', 'y'))
        one.row_geometry = geometry(row, one.pads)
        out.footprints[row.name] = one
    return _renewed(pcb, out, new)


def _renewed(pcb, out, new):
    """the view `out` of `pcb` with its nets' pads the view's own: `new` {id of a pad: the view's}"""
    out.nets = {}
    for i, net in pcb.nets.items():
        if any(id(p) in new for p in net.pads):
            net = copy.copy(net)
            net.pads = [new.get(id(p), p) for p in net.pads]
        out.nets[i] = net
    out.pads_by_net = {i: [new.get(id(p), p) for p in ps] for i, ps in pcb.pads_by_net.items()}
    return out


def shown_caps(caps, rows):
    """the captures `caps` {bus: {'st': ..}} as the view has them: each one's own board, its destination parts and its lanes' pads there"""
    if not rows:
        return caps
    row_of = {r: row for row in rows for r in row.refs}
    out = {}
    for bus, cap in caps.items():
        st = cap['st']
        dests = list(st.get('dests') or [st['dref']])
        if not any(r in row_of for r in dests):
            out[bus] = cap
            continue
        named = lambda r: row_of[r].name if r in row_of else r          # noqa: E731
        view = shown(st['pcb'], rows)
        pads = {(p.component_ref, p.pad_number): p for row in rows for p in view.footprints[row.name].pads}
        own = lambda p: pads.get((named(p.component_ref), f'{p.component_ref}:{p.pad_number}'), p)            # noqa: E731
        out[bus] = dict(cap, st=dict(st, pcb=view, dests=list(dict.fromkeys(map(named, dests))), dref=named(st['dref']),
                                     dst_pad={n: own(p) for n, p in st['dst_pad'].items()}, real=st))
    return out


def part_of(pad):
    """the real part a pad of the view is on"""
    return getattr(pad, 'part', pad.component_ref)


def parts(refs, rows):
    """the real parts of `refs`, each row's own in its place"""
    by = {row.name: row.refs for row in rows}
    return [r for ref in refs for r in by.get(ref, [ref])]
