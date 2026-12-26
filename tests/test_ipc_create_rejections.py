#!/usr/bin/env python3
"""KiCad's per-item refusals on create reach the apply result and its text.

A CreateItems reply carries one status per item, and KiCad refuses items it
will not take (KiCad 11.0.0-rc1 refused 208 tracks of one route). kipy's
Board.create_items unwraps EVERY result, refused or not, so the adapter
counted what it SENT: "688 added" with 208 of them never on the board.

On a stand-in board that answers CreateItems the way KiCad does -- a real
CreateItemsResponse, every third item refused with KiCad's code and message,
and kipy's own create_items beside it -- this checks:

  1. `kicad_ipc_adapter.create_items_checked` returns what was kept and,
     for each refusal, the item, its status code and KiCad's message;
  2. `apply_routing_results` counts the tracks and vias KiCad KEPT and
     carries `rejected`, `rejected_by_kind` and `rejected_reasons`, and the
     commit prints a WARNING naming them -- the text the routing tabs show
     (`rejection_line`);
  3. `result_apply.apply_poses_and_copper` (the Autorouter / Bus / QFN
     lattice Apply) counts the same way;
  4. a board that cannot report (no kipy client: a test stand-in) falls back
     to create_items and reports no refusal;
  5. a large step: its items go in several messages of one commit, every one
     answered for, over a connection that waits longer than kicad-python's
     own two seconds (KiCad 11 takes a millisecond for each new track).

Needs kipy; exits 77 with SKIP: without it.
"""
import contextlib
import io
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router'),
                os.path.join(ROOT, 'kicad_routing_plugin')]

FAILS = []
REASON = 'track width below the minimum'


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name
          + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def main():
    try:
        import kipy  # noqa: F401
        from kipy.board_types import unwrap
        from kipy.proto.common.commands.editor_commands_pb2 import (
            CreateItemsResponse, ItemCreationResult, ItemStatus, ItemStatusCode)
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with "
              "kicad-python (KiCad's, or the plugin's venv)")
        return 77
    import kicad_ipc_adapter as A
    from kicad_parser import Net, Segment, Via

    class _Kicad:
        """KiCad's side of CreateItems: every third item refused."""

        def __init__(self):
            self.sent, self.messages = 0, []

        def send(self, cmd, rtype):
            assert rtype is CreateItemsResponse
            r = CreateItemsResponse()
            self.messages.append(len(cmd.items))
            for i, any_item in enumerate(cmd.items):
                self.sent += 1
                bad = i % 3 == 2
                r.created_items.append(ItemCreationResult(
                    status=ItemStatus(code=(ItemStatusCode.ISC_INVALID_DATA if bad
                                            else ItemStatusCode.ISC_OK),
                                      error_message=REASON if bad else ''),
                    item=any_item))
            return r

    class Board:
        """A kipy Board's commit slice; create_items is kipy's own (every
        result unwrapped, refused or not)."""

        def __init__(self, client=True):
            self._kicad = _Kicad() if client else None
            self._doc = (__import__('kipy.proto.common.types', fromlist=['DocumentSpecifier'])
                         .DocumentSpecifier()) if client else None
            self.nets = [types.SimpleNamespace(name='N1'), types.SimpleNamespace(name='N2')]
            self.kept = []

        def get_nets(self):
            out = []
            for n in self.nets:
                k = kipy.board_types.Net()
                k.name = n.name
                out.append(k)
            return out

        def create_items(self, items):
            if self._kicad is None:
                self.kept.extend(items)
                return list(items)
            r = self._kicad.send(_cmd(items), CreateItemsResponse)
            return [unwrap(x.item) for x in r.created_items]

        def begin_commit(self):
            return object()

        def push_commit(self, *_a):
            pass

        def drop_commit(self, *_a):
            pass

        def remove_items(self, _i):
            pass

        def update_items(self, _i):
            pass

        def get_vias(self):
            return []

        def get_tracks(self):
            return []

    def _cmd(items):
        from kipy.proto.common.commands.editor_commands_pb2 import CreateItems
        from kipy.util import pack_any
        c = CreateItems()
        c.items.extend([pack_any(i.proto) for i in items])
        return c

    print('1. create_items_checked')
    b = Board()
    nm = A.NetMap(b)
    items = [A.make_track(nm, 0, i, 1, i, 0.2, 'F.Cu', net_name='N1') for i in range(6)]
    created, rejected = A.create_items_checked(b, items)
    check('4 of 6 kept, 2 refused', (len(created), len(rejected)) == (4, 2),
          (len(created), len(rejected)))
    check('each refusal names its item, KiCad\'s code and message',
          all(it is items[i] and c == 'ISC_INVALID_DATA' and m == REASON
              for (it, c, m), i in zip(rejected, (2, 5))), rejected)
    check('kipy\'s own create_items hides them (the defect)',
          len(b.create_items(items)) == 6)

    print('2. apply_routing_results')
    pcb = types.SimpleNamespace(nets={1: Net(net_id=1, name='N1'),
                                      2: Net(net_id=2, name='N2')})
    segs = [Segment(start_x=0, start_y=i, end_x=1, end_y=i, width=0.2,
                    layer='F.Cu', net_id=1) for i in range(5)]
    vias = [Via(x=5, y=i, size=0.6, drill=0.3, layers=['F.Cu', 'B.Cu'], net_id=2)
            for i in range(4)]
    rd = {'results': [{'new_segments': segs, 'new_vias': vias}]}
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        counts = A.apply_routing_results(Board(), rd, pcb_data=pcb)
    # 9 items sent in order (5 tracks, then 4 vias): indexes 2, 5, 8 refused
    # -> tracks 2 (Track), vias 5 and 8 (Via)
    check('tracks counted as KiCad kept them: 4 of 5', counts.get('tracks') == 4, counts)
    check('vias counted as KiCad kept them: 2 of 4', counts.get('vias') == 2, counts)
    check('rejected 3, by kind and by reason',
          counts.get('rejected') == 3
          and counts.get('rejected_by_kind') == {'Track': 1, 'Via': 2}
          and counts.get('rejected_reasons') == {f'ISC_INVALID_DATA: {REASON}': 3},
          {k: counts.get(k) for k in ('rejected', 'rejected_by_kind', 'rejected_reasons')})
    said = out.getvalue()
    check('the commit WARNS, naming them', 'WARNING' in said and 'REFUSED 3' in said
          and REASON in said, said[-300:])
    line = A.rejection_line(counts)
    check('rejection_line: the text the tabs show',
          line.startswith('KiCad REFUSED 3 item(s)') and '1 Track' in line
          and '2 Via' in line, line)
    check('A.LAST_REJECTIONS holds them', len(A.LAST_REJECTIONS) == 3)

    print('3. result_apply.apply_poses_and_copper')
    from kicad_routing_plugin import result_apply as RA
    res = types.SimpleNamespace(nets=pcb.nets, vias=vias, segments=segs)
    plan = {'_removed': [], '_kept': [], '_add_segs': segs, '_add_vias': vias,
            'kept': 0, 'removed': 0, 'tracks_added': 5, 'vias_added': 4}
    with contextlib.redirect_stdout(io.StringIO()):
        cstats, _z = RA.apply_poses_and_copper(Board(), res, [], copper=plan)
    check('tracks and vias added: what KiCad kept (4, 2), and the refusals',
          cstats.get('tracks_added') == 4 and cstats.get('vias_added') == 2
          and cstats.get('rejected') == 3, cstats)

    print('4. a board with no kipy client')
    with contextlib.redirect_stdout(io.StringIO()):
        counts = A.apply_routing_results(Board(client=False), rd, pcb_data=pcb)
    check('falls back to create_items, no refusal',
          counts.get('tracks') == 5 and counts.get('vias') == 4
          and counts.get('rejected') == 0, counts)

    print('5. a large step')
    b, n = Board(), 2 * A.ITEMS_A_MESSAGE + 500
    created, rejected = A.create_items_checked(b, [items[0]] * n)
    check('its items in several messages, each answered for',
          b._kicad.messages == [A.ITEMS_A_MESSAGE, A.ITEMS_A_MESSAGE, 500] and len(created) + len(rejected) == n
          and len(rejected) == 2 * (A.ITEMS_A_MESSAGE // 3) + 500 // 3, (b._kicad.messages, len(created), len(rejected)))
    A._KICAD_SINGLETON = None
    os.environ.setdefault('KICAD_API_SOCKET', 'ipc:///nowhere/api.sock')
    check("the connection waits longer than kicad-python's 2 s", A.connect()._client._timeout_ms == A.ANSWER_MS > 60_000)

    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
