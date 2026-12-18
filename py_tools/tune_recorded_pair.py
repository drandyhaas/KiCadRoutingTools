#!/usr/bin/env python3
"""Try a small skew correction on a connected pair or a series chain.

    python3 py_tools/tune_recorded_pair.py in.kicad_pcb new_dir --pair ac-chain:DPA+DPB

For a board that is already saved. route_diff retries, before it writes,
a chain it had matched and its own cleanup then moved out of tolerance
(#2196). A chain its matcher never brought inside the tolerance gets no
retry there, and run again on the saved board route_diff skips the
connected nets and changes nothing. This starts from the saved copper.

One 45-degree jog on one straight track, no ripping. Read the original
intra_pair_tolerance records, including the named pads on both sides of
each series part. Keep the staged board only if every requested record
passes on disk.

Each position of the jog is graded before it is kept, by what the staged
board is graded by at the end: it adds no row to the input's check_drc
findings, none to KiCad's errors, no open connection to any net in
KiCad's report, and it leaves check_connected's result as it was. A
position that adds a row leaves the next one to try. The positions that
keep the board's grading clearance to other nets' copper are tried
first, on every eligible track, and the others after them. At most the
80 positions of each eligible straight track are graded, so a refusal
costs at most that many runs of the three checks for each such track.

A finding the input already has stays the input's unless the jog changes
its row: a length or skew row of a net that takes the jog reads as new.
A track the input's findings name is not tuned. Requires kicad-cli and,
for pours, KiCad's Python.
This is a candidate for board review. Recheck returns, impedance and
coupling against the design brief before adopting it.
"""
KRT_TOOL = {'scope': ['routing'], 'kind': 'actor'}

import _path  # noqa: F401
import argparse
from collections import Counter
from itertools import product
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import tempfile

from shapely import LineString, Point, STRtree

from chain_length import measure_chain
from copy_board import copy_siblings
from kicad_parser import (_track_blocks, board_uses_name_nets, is_immutable_copper,
                          pad_on_layer, parse_kicad_pcb)
from kicad_writer import generate_segment_sexpr
from net_queries import _copper_pads, net_match_length, net_pads_joined, net_self_overlap
from protected_nets import AC_CHAIN_PREFIX, INTRA_KEY
from tool_records import effective_namespace


def paths(key, rec):
    if key.startswith(AC_CHAIN_PREFIX):
        p, n, pads = rec['p_nets'], rec['n_nets'], rec.get('pads')
    else:
        p, n = [key], [rec['n']]
        lane = rec.get('lane')
        if 'lane' in rec and (not isinstance(lane, dict) or set(lane) != {'p', 'n'}):
            raise ValueError(f'incomplete lane record {key}')
        pads = {key: lane['p'], n[0]: lane['n']} if lane else None
    if (not p or len(p) != len(n) or len(set(p + n)) != 2 * len(p)
            or (pads is not None and set(pads) != set(p + n))):
        raise ValueError(f'incomplete or ambiguous pair record {key}')
    if pads is not None:
        for pair in pads.values():
            if (not isinstance(pair, list) or len(pair) != 2 or pair[0] == pair[1]
                    or not all(isinstance(s, str) and s.strip() for s in pair)):
                raise ValueError(f'incomplete named endpoints for {key}')
    return p, n, pads


def measure(pcb, key, rec):
    """Signed skew, with the same precision as check_drc."""
    p, n, pads = paths(key, rec)
    ids = {net.name: i for i, net in pcb.nets.items()}
    mode = 'pin_pair' if pads else 'total'
    if len(p) == 1:
        a, b = [net_match_length(pcb, ids[name], mode, pads=(pads or {}).get(name))
                for name in (p[0], n[0])]
        return None if a is None or b is None else a - b
    sides = [measure_chain(pcb, side, mode, pads=pads) for side in (p, n)]
    if any(s['unbridged'] or s['track_mm'] is None for s in sides):
        return None
    return round(sides[0]['track_mm'] - sides[1]['track_mm'], 4)


def obstacles(pcb, layer):
    """Conservative pad disks. This only screens positions, never grades them."""
    items = [(LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]), s.width / 2, s)
             for s in pcb.segments if s.layer == layer]
    items.extend((Point(v.x, v.y), v.size / 2, v) for v in pcb.vias)
    items.extend((Point(p.global_x, p.global_y), math.hypot(p.size_x, p.size_y) / 2, p)
                 for f in pcb.footprints.values() for p in f.pads if pad_on_layer(p, layer))
    return STRtree([x[0] for x in items]), items, max(x[1] for x in items)


def grading_clearance(path):
    """The clearance check_drc grades `path` at when it is given none: the
    project's, and 0.2 mm when no project gives one or it cannot be read.
    Here it only orders the positions."""
    from fix_kicad_drc_settings import find_project, project_grading_clearance
    try:
        project = json.loads(Path(find_project(str(path))).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        project = {}
    return project_grading_clearance(project)[0] or .2


def positions(s, delta, index, clearance, close):
    # Replacing 2h by two diagonals of length sqrt(2)*h adds delta.
    # Limit the excursion and leave at least three widths across the flat.
    h = delta / (2 * (math.sqrt(2) - 1))
    w = s.width
    origin, end = complex(s.start_x, s.start_y), complex(s.end_x, s.end_y)
    length = abs(end - origin)
    flat, margin = 3.2 * w, max(.4, 2 * w)
    spare = length - 2 * h - flat - 2 * margin
    if spare < 0 or not w <= h <= 1.5:
        return
    step = (end - origin) / length
    if min(abs(step.real), abs(step.imag), abs(abs(step.real) - abs(step.imag))) > 1e-6:
        return
    tree, items, radius = index
    for j in sorted(range(1, 41), key=lambda x: abs(x - 20)):
        for sign in (-1, 1):
            start = origin + step * (margin + spare * j / 41)
            ramp = h + 1j * sign * h
            zs = [start + step * q for q in (0, ramp, ramp + flat, 2 * h + flat)]
            points = [(round(z.real, 6), round(z.imag, 6)) for z in zs]
            line = LineString(points)
            near = False
            for i in tree.query(line, predicate='dwithin', distance=radius + 2 * w + clearance):
                other, r, item = items[i]
                if item is s:
                    continue
                apart = line.distance(other)
                gap = w if item.net_id == s.net_id else min(.1, w)
                if apart < w / 2 + r + gap - 1e-6:
                    break
                near = near or (item.net_id != s.net_id
                                and apart < w / 2 + r + clearance - 1e-6)
            else:
                # The positions that keep `clearance` to every other net's
                # copper, or with `close` those that do not.
                if near == close:
                    yield [(s.start_x, s.start_y), *points, (s.end_x, s.end_y)]


def plain_tracks(text):
    """Only plain straight tracks with a unique, unreferenced UUID.

    A regenerated segment cannot represent a mask opening, a group
    membership or an unknown property. Leave all those blocks intact.
    """
    blocks, broken = _track_blocks(text)
    if broken:
        raise ValueError('incomplete track blocks')
    counts = Counter(re.findall(r'[0-9a-fA-F-]{36}', text))
    result = {}
    for kind, at, block in blocks:
        if kind != 'segment':
            continue
        uid = re.search(r'\(uuid\s+"?([0-9a-fA-F-]{36})"?\)', block)
        if not uid or counts[uid[1]] != 1:
            continue
        fields = sorted(re.findall(r'\(([^()\s]+)', block))
        if fields == ['end', 'layer', 'net', 'segment', 'start', 'uuid', 'width']:
            result[uid[1]] = (at, at + len(block))
    return result


def replace(text, pcb, segment, vertices, offsets):
    nid = segment.net_id
    name = pcb.nets[nid].name if board_uses_name_nets(text) else None
    added = [generate_segment_sexpr(a, b, segment.width, segment.layer, nid, name)
             for a, b in zip(vertices, vertices[1:])]
    start, end = offsets[segment.uuid]
    return text[:start] + '\n'.join(added) + text[end:]


def passes(delta, rec):
    limit = float(rec['tolerance_mm'])
    if not math.isfinite(limit) or limit < 0:
        raise ValueError('invalid recorded tolerance')
    return delta is not None and abs(delta) <= limit + 1e-6


# The check_drc rows that read a route's length and nothing else. A jog of
# one size adds the same length wherever it sits on its track, so when these
# are all a position adds, no other position on that track can pass.
#   skew-out-of-range        a member's length against its group's longest
#   chain-skew-out-of-range  the summed lengths of a chain's two sides
#   length-out-of-range      one net's length against its rule's window
# diff-pair-uncoupled is not one of them: the length a pair runs coupled
# depends on where the jog leaves the mate.
LENGTH_ROWS = ('skew-out-of-range', 'chain-skew-out-of-range', 'length-out-of-range')


def tune(path, dst, key, records, checks=None):
    """Write to `dst` the first jog that every check passes, and return the
    net it is on. A check maps a board to its rows, and a position passes one
    when it adds no row to the input's: check_drc alone by default, which
    needs no KiCad; run() gives all three."""
    checks = checks or (findings,)
    pcb = parse_kicad_pcb(str(path))
    original = path.read_text(encoding='utf-8')
    rec = records[key]
    p, n, pads = paths(key, rec)
    offsets = plain_tracks(original)
    diff = measure(pcb, key, rec)
    if diff is None or passes(diff, rec):
        raise ValueError(f'{key} is unmeasured or already passes')
    ids = {net.name: i for i, net in pcb.nets.items()}
    from length_matching import _keepout_gate, _bump_in_keepout
    refuses = _keepout_gate(pcb)
    indexes = {}
    clearance = grading_clearance(path)
    copy_siblings(str(path), str(dst))
    known = [check(path) for check in checks]
    rows = sum(known, Counter())
    # Over every member and track, first the positions that keep the grading
    # clearance to other nets' copper, then the others in the same order.
    # check_drc grades each one: the order saves its runs where a track has
    # no room and another has.
    left = set()
    for close, net in product((False, True), p if diff < 0 else n):
        nid = ids[net]
        tracks = [s for s in pcb.segments if s.net_id == nid]
        if (not net_pads_joined(pcb, nid) or any(is_immutable_copper(s) or s.graphic for s in tracks)
                or any(v.net_id == nid and is_immutable_copper(v) for v in pcb.vias)):
            continue
        endpoints = (pads or {}).get(net)
        if endpoints is None and len(_copper_pads(pcb, nid)) != 2:
            continue
        length = net_match_length(pcb, nid, 'pin_pair', pads=endpoints)
        if length is None:
            continue
        others = {k: measure(pcb, k, row) for k, row in records.items()
                  if k != key and net in sum(paths(k, row)[:2], [])}
        for s in sorted(tracks, key=lambda a: -math.hypot(a.end_x-a.start_x, a.end_y-a.start_y)):
            # A finding the input already has on this track names its ends,
            # so it would read as a new row at every position of a jog.
            if s.uuid not in offsets or s.uuid in left or named(rows, s):
                continue
            if s.layer not in indexes:
                indexes[s.layer] = obstacles(pcb, s.layer)
            for verts in positions(s, abs(diff), indexes[s.layer], clearance, close):
                spans = [(*a, *b) for a, b in zip(verts, verts[1:])]
                if refuses and _bump_in_keepout(refuses, spans, s.width, s.layer, [nid]):
                    continue
                dst.write_text(replace(original, pcb, s, verts, offsets), encoding='utf-8')
                trial = parse_kicad_pcb(str(dst))
                tid = next(i for i, t in trial.nets.items() if t.name == net)
                gain = net_match_length(trial, tid, 'pin_pair', pads=endpoints)
                # Extra copper on a stub changes a total without changing the
                # path between pins. Require the actual gain on that path.
                if gain is None or abs(gain - length - abs(diff)) > .0002:
                    break
                if not passes(measure(trial, key, rec), rec):
                    break
                # A local half can have its own passing target. Try another
                # member in that case, even if this jog fixed the whole chain.
                if any(not preserved(old, measure(trial, k, records[k]), records[k])
                       for k, old in others.items()):
                    break
                overlap, _ = net_self_overlap(trial, tid)
                if not net_pads_joined(trial, tid) or overlap != 0:
                    break
                # The screen reads tracks, vias and pad disks only, so the
                # checks grade each position. One that adds a row at a place
                # (the board edge, a hole, a pour's neck) leaves the next
                # position to try.
                added = new_rows(checks, known, dst)
                if not added:
                    return net
                if all(json.loads(row)['type'] in LENGTH_ROWS for row in added):
                    break
            else:
                continue
            # What made the search leave this track holds wherever the jog
            # sits on it, so the second pass does not try it again.
            left.add(s.uuid)
    raise ValueError(f'{key} has no eligible correction')


def new_rows(checks, known, path):
    """What `path` adds to the input's rows, from the first check that
    finds any: a later check is not run on a board an earlier one refuses."""
    for check, base in zip(checks, known):
        rows = check(path) - base
        if rows:
            return rows
    return Counter()


def named(rows, s):
    """Do these findings name track `s`? A row gives its track's ends."""
    ends = [s.start_x, s.start_y, s.end_x, s.end_y]
    return any(value in (ends, ends[2:] + ends[:2])
               for row in rows for value in json.loads(row).values())


def preserved(old, new, rec):
    return old is None or (new is not None and (passes(new, rec) or abs(new) <= abs(old)))


def findings(path):
    report = path.with_suffix('.drc.json')
    script = Path(__file__).resolve().parents[1] / 'py_router' / 'check_drc.py'
    result = subprocess.run([sys.executable, str(script), str(path), '--json', str(report)],
                            stdout=subprocess.DEVNULL)
    doc = json.loads(report.read_text(encoding='utf-8'))
    errors = [item for item in doc['items'] if not item.get('accepted')]
    if len(errors) != doc['violations'] or result.returncode != int(bool(errors)):
        raise ValueError('incomplete DRC evidence')
    return Counter(json.dumps(item, sort_keys=True) for item in errors)


def native(path):
    """KiCad's own errors and open connections on `path`, zones refilled."""
    from kicad_oracle import find_kicad_cli
    cli = find_kicad_cli()
    if not cli:
        raise ValueError('KiCad CLI required for native verification')
    output = path.with_suffix('.native.json')
    subprocess.run([cli, 'pcb', 'drc', str(path), '--refill-zones', '--severity-all',
                    '--format', 'json', '-o', str(output)], check=True,
                   stdout=subprocess.DEVNULL)
    drc = json.loads(output.read_text(encoding='utf-8'))
    output.unlink()
    return kicad_rows(drc)


def kicad_rows(drc):
    """The errors and open connections of a kicad-cli report, as rows that
    two runs can be compared by."""
    # KiCad gives an item without a uuid a new one at every load, so an error
    # is its type and each item's description and place.
    rows = [dict(type=row['type'], description=row['description'], items=sorted(
        [item['description'], item['pos']['x'], item['pos']['y']] for item in row['items']))
        for row in drc['violations'] if row['severity'] == 'error']
    # It names one open connection through different items from run to run,
    # so those are counted for each net: the names in square brackets.
    rows += [dict(type=row['type'], nets=sorted({
        name for item in row['items'] for name in re.findall(r'\[(.*)\]', item['description'])}))
        for row in drc['unconnected_items']]
    return Counter(json.dumps(row, sort_keys=True) for row in rows)


def connectivity(path):
    """check_connected's open nets on `path`, as one row: any change is new."""
    from board_score import score_connectivity
    doc = score_connectivity(str(Path(__file__).resolve().parents[1]), str(path))
    if not doc.get('ran'):
        raise ValueError('incomplete connectivity evidence')
    row = {k: doc.get(k) for k in ('unrouted', 'broken', 'nets', 'unrouted_pads')}
    return Counter([json.dumps(dict(row, type='connectivity'), sort_keys=True)])


def verify(path, base):
    """Refuse what the candidate adds to the input's own reports. An error or
    an open net the input already has is the input's, as in `findings`."""
    extra = native(path) - native(base)
    if extra:
        raise ValueError('new KiCad errors or open connections: ' + next(iter(extra)))
    if connectivity(path) != connectivity(base):
        raise ValueError('connectivity changed')


def run(src, out, keys):
    from copy_board import copy_board
    from kicad_exact_fill import write_filled_board
    if not keys or len(set(keys)) != len(keys):
        raise ValueError('provide distinct pair records')
    if src.suffix != '.kicad_pcb' or out.exists() or out.is_symlink():
        raise ValueError('use a .kicad_pcb input and a new output directory')
    records = effective_namespace(str(src))[INTRA_KEY]
    before = parse_kicad_pcb(str(src))
    with tempfile.TemporaryDirectory(dir=out.parent) as temp:
        folder = Path(temp)
        base = folder / 'original.kicad_pcb'
        copy_board(str(src), str(base))
        current = base
        edited = {}
        for i, key in enumerate(keys):
            trial = folder / f'trial{i}.kicad_pcb'
            edited[key] = tune(current, trial, key, records, (findings, native, connectivity))
            current = trial
        ready = folder / 'output'
        ready.mkdir()
        final = ready / src.name
        copy_board(str(current), str(final))
        if before.zones:
            fill = write_filled_board(str(current), str(final), project_from=str(base),
                                      baseline_file=str(base))
            if not fill.ok:
                raise ValueError(f'KiCad refill failed: {fill.reason}')
        after = parse_kicad_pcb(str(final))
        if effective_namespace(str(final)).get(INTRA_KEY) != records:
            raise ValueError('recorded targets changed')
        for k, row in records.items():
            a, b = measure(before, k, row), measure(after, k, row)
            if not preserved(a, b, row) or (k in edited and not passes(b, row)):
                raise ValueError(f'{k} lost its measurement or missed tolerance')
            if k in edited:
                print(f'{k} via {edited[k]}: skew {abs(a):.6f} -> {abs(b):.6f} mm')
        verify(final, base)
        extra = findings(final) - findings(base)
        if extra:
            raise ValueError('new KRT design-rule findings: ' + next(iter(extra)))
        final.with_suffix('.drc.json').unlink()
        ready.rename(out)
    print(f'Checked candidate written to {out / src.name}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('board', type=Path)
    parser.add_argument('new_dir', type=Path)
    parser.add_argument('--pair', action='append', required=True, help='record key, repeatable')
    args = parser.parse_args()
    from redo_record import record_invocation
    record_invocation()
    try:
        run(args.board, args.new_dir, args.pair)
    except (ValueError, KeyError, OSError, subprocess.SubprocessError) as exc:
        print(f'No candidate published: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
