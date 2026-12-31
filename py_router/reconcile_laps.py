"""The board route.py's final reconciliation hands on: the best of the board
before its laps and the board after each of them.

A lap retries the open nets with the right to pull out nets that were whole,
and a net it leaves open is the next lap's to retry. So a lap that leaves the
board worse may lead to a better one and never ends the laps; but the last lap
need not leave the best board, and what the last lap left used to ship. Every
board is kept and graded here (`LapBoard`), and the best goes on
(`hand_on_best`), with the run's records as they stood when it was reached.

Best, in the order the project grades a routed board in: the fewest open nets,
then the fewest joins still missing, then the fewest of the open nets owning a
pour, then the fewest vias, then the least track. Of equals the latest, which
leaves the board alone.
"""
from __future__ import annotations

import copy
import math
import os
import shutil
import tempfile

#: The change-set lists the laps extend (results_data keys)
CHANGE_LISTS = ('results', 'segments_to_remove', 'vias_to_remove',
                'all_swap_vias', 'all_swap_segments',
                'all_segment_modifications', 'pad_swaps',
                'single_ended_target_swap_info',
                'exclusion_zone_lines', 'boundary_debug_labels')


def _poses(pcb):
    """{footprint key: pose} -- where the parts stand (a lap may move a cap)"""
    return {k: (round(fp.x, 4), round(fp.y, 4),
                round(float(fp.rotation or 0.0), 3), fp.layer)
            for k, fp in (getattr(pcb, 'footprints', None) or {}).items()}


class LapBoard:
    """The board the run would ship now, graded, with everything a later lap
    may change, so that `restore` puts it back exactly.

    CLI (`results_data` None): the written board and its sibling files (a lap
    syncs the project's floors to its copper). GUI: the change-set and the
    model's parts. Both fronts: the model's copper by value and the ledgers of
    the run (repair_planes._BoardState), and the records noted for the
    output's project.

    `grades` is {net name: (connected, disconnected pads, joins needed)} of
    every net with two pads or more on the board, on the fill model;
    `open_nets` the names of the open ones, by KiCad's word where hand_on_best
    has had it."""

    def __init__(self, pcb_data, output_file, results_data, write_model,
                 before=None, **about):
        from improvement_gate import copper_signature, net_connectivity_map
        from kicad_parser import parse_kicad_pcb, pour_zones
        from plane_fill_model import CopperView
        from repair_planes import _BoardState
        import fix_kicad_drc_settings
        import protected_nets
        self._args = (pcb_data, output_file, results_data, write_model)
        #: what the caller has to say of the run at this board
        self.about = about
        lists, records, self.file = [], [], None
        if results_data is not None:
            lists = [results_data.setdefault(k, []) for k in CHANGE_LISTS]
            records = [results_data] + list(results_data['results'])
            segs, vias = write_model(results_data)
            # (copies: a later lap may move an end or a via in place)
            board = CopperView(pcb_data,
                               [copy.copy(s) for l in segs.values() for s in l],
                               [copy.copy(v) for l in vias.values() for v in l])
        else:
            self.file = os.path.join(tempfile.mkdtemp(prefix='lap_board_'),
                                     'board.kicad_pcb')
            self._copy(output_file, self.file)
            board = parse_kicad_pcb(output_file)
        notes = protected_nets._notes
        self.books = _BoardState(
            pcb_data, lists=lists,
            records=records + [fix_kicad_drc_settings._INRUN_PROJECT_WRITES,
                               notes] + list(notes.values()))
        self.parts = [(o, dict(vars(o))) for fp in pcb_data.footprints.values()
                      for o in (fp, *fp.pads)]
        self.poses = _poses(pcb_data)
        name = {i: n.name for i, n in board.nets.items()}
        placed = _poses(board)
        #: each pad's net: a swap of two pads is not undone here (the
        #: schematics may have been written)
        self.pad_nets = [p.net_name for fp in board.footprints.values()
                         for p in fp.pads]
        reuse = (before._graded if before is not None
                 and before._graded[2] == placed else None)
        grades = net_connectivity_map(board, reuse=reuse and reuse[:2])
        self._graded = (board, grades, placed)
        if before is not None:
            before._graded = (None, None, None)       # (its board is done with)
        self.grades = {name[i]: g for i, g in grades.items()}
        self.open_nets = [n for n, g in self.grades.items() if not g[0]]
        self.pours = {name.get(z.net_id) for z in pour_zones(board.zones)}
        self.vias = len(board.vias)
        self.track = round(sum(math.hypot(s.end_x - s.start_x,
                                          s.end_y - s.start_y)
                               for s in board.segments
                               if not getattr(s, 'graphic', False)), 1)
        self.signature = copper_signature(board.segments, board.vias, name.get)

    @staticmethod
    def _copy(src, dst):
        from copy_board import copy_siblings
        # (with its time stamp: a refill already made of this file is found)
        shutil.copy2(src, dst)
        copy_siblings(src, dst)

    def again(self):
        """This board after a pass laid copper on it (it is the one the run
        would ship now)."""
        st = LapBoard(*self._args, before=self, **self.about)
        st.signature = self.signature           # (as the lap left it)
        self.drop()
        return st

    def restore(self):
        pcb_data, output_file = self._args[:2]
        if self.file:
            self._copy(self.file, output_file)
        moved = self.poses != _poses(pcb_data)
        if moved:
            for o, was in self.parts:
                vars(o).update(was)
        self.books.restore()
        if moved:
            from via_span import _forget_copper
            _forget_copper(pcb_data)

    def drop(self):
        if self.file:
            shutil.rmtree(os.path.dirname(self.file), ignore_errors=True)

    def graded(self, kicad):
        """`grades` with KiCad's word (`kicad`, {net name: grade}) where it
        has spoken, which outranks the fill model's."""
        return {n: kicad.get(n, e) for n, e in self.grades.items()}

    def key(self, grades):
        """(open nets, joins missing, open nets owning a pour, vias, track)
        of the board under these grades: smaller is better."""
        bad = {n: e for n, e in grades.items() if not e[0]}
        return (len(bad), sum(max(1, e[2]) for e in bad.values()),
                len(self.pours & set(bad)), self.vias, self.track)


def hand_on_best(boards, verified, asked, audit, exact, takes,
                 on_table=True):
    """Put the best of `boards` -- the LapBoards of a reconciliation, the one
    before its first lap first, the latest last -- on the table. Returns
    (that LapBoard, its audit record or None, [each board's key, None for one
    that has a pour open by the model and was not graded in full]).

    The fill model cannot settle every pour. `verified` are the pours KiCad
    verified whole before the laps, `asked` the ones it left open; a pour the
    model grades differently on two of the boards is asked too. A board is
    ranked with all of these taken as whole, which it cannot beat, and only
    the first in that order is graded in full, then the next for as long as it
    could still be the better one. In full is as the board would ship:
    `audit(lap board)` re-audits the verified pours of the board on the table
    and welds what a lap cut -- it returns (record, the LapBoard with the
    weld, {net name: KiCad's grade of a pour left cut}) -- and `exact(names)`
    is KiCad's grade of the asked ones, {} where it has none to give.

    `takes(grades)` says whether the run's improvement gate would take the
    board: one it would not is as good as the run's input, so it goes on only
    before a board the audit refuses (record['verdict'] == 'refused'), and
    that one only when no other can. A board from before a pad swap cannot be
    put back. `on_table` False: no board of the list is on the table as it is
    (the last lap died half way)."""
    last = len(boards) - 1
    left = []                                                # latest first
    for i in range(last, -1, -1):
        b = boards[i]
        if b.pad_nets == boards[last].pad_nets and not (
                i and any((b.signature, b.poses) == (c.signature, c.poses)
                          for c in (boards[j] for j in left))):
            left.append(i)          # (not a lap the next one left as it was)
    asked = set(asked).union(
        n for n in boards[last].pours - set(verified)
        if len({boards[i].grades.get(n) for i in left}) > 1)
    whole = {n: (True, 0, 0) for n in asked.union(verified)}
    first, recs, best = boards[0], {}, None
    on = last if on_table else None

    def key(b, kicad, refused=False):
        g = b.graded(kicad)
        b.open_nets = [n for n, e in g.items() if not e[0]]
        return (2 * refused + (not takes(g)),) + b.key(g)
    keys, full = [key(b, whole) for b in boards], set()

    def better(i, j):
        return (keys[i], -i) < (keys[j], -j)

    # nothing open after the last lap: no board before it can connect more
    i = last if not keys[last][1] else min(left, key=lambda k: keys[k])
    while True:
        if on != i:
            boards[i].restore()
            on = i
        kicad = {n: whole[n] for n in verified}
        if verified and boards[i] is not first:
            recs[i], boards[i], cut = audit(boards[i])
            if recs[i]['verdict'] == 'unchecked':
                # whole still, where the model sees what it saw then
                kicad = {n: whole[n] for n in verified
                         if boards[i].grades.get(n) == first.grades.get(n)}
            kicad.update(cut)
        if asked:
            kicad.update(exact(sorted(asked)))
        keys[i] = key(boards[i], kicad,
                      recs.get(i, {}).get('verdict') == 'refused')
        full.add(i)
        left.remove(i)
        best = i if best is None or better(i, best) else best
        if not left or not any(keys[best][:2]):
            break
        i = min(left, key=lambda k: keys[k])
        if not better(i, best):
            break
    if on != best:
        boards[best].restore()
    if keys[best][0] > 1:
        recs[best].update(verdict='kept', why='a lap swapped pads, and no '
                          'board from before a swap is put back')
    refused = [r for r in recs.values() if r['verdict'] == 'refused']
    # (a lap that was not weighed has a key with every pour asked taken as
    # whole: 0 open, where the model may have one open)
    told = lambda i: i in full or all(boards[i].grades.get(n, (True,))[0] for n in whole)       # noqa: E731
    return (boards[best], recs.get(best) or (refused or [None])[0],
            [k[1:] if told(i) else None for i, k in enumerate(keys)])
