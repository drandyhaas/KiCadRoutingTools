#!/usr/bin/env python3
"""A change KiCad does not carry out reaches the apply result, and a pad reaches KiCad inside its footprint.

An UpdateItems reply has one status per item, as a CreateItems reply has (test_ipc_create_rejections.py), and kipy's
Board.update_items drops them. KiCad 11 refuses a PAD that is sent like a track ("Tried to create a pad in UNDEFINED, which is
not a footprint"): after a polarity or target swap the tracks lay on pads that had kept their old nets, and nothing said so.

On a stand-in KiCad that answers as KiCad 11.0.0-rc1 does (measured) this checks `kicad_ipc_adapter`:

  1. `update_items_checked`: each pad goes with its own footprint as the message's container, the rest without one, and all
     are taken; by the pad's own word for its footprint, and, from a KiCad too old to say, by the footprint that lists it;
  2. `apply_routing_results` with a pad swap: the two pads have each other's nets on the board;
  3. KiCad refuses the pads: the commit is dropped and raises, naming them, and no track of it was sent;
  4. a track that is gone: the change is counted and named, the rest of the commit goes through;
  5. a board with no kipy client falls back to update_items;
  6. `apply_teardrops` (#489 section 9): on every pad, in its footprint, and every via, in one undo step; none left to do the
     second time; a KiCad that does not keep the setting is said so, not counted.

Needs kipy; exits 77 with SKIP: without it.
"""
import contextlib
import io
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]
FAILS = []
NOT_IN_A_FOOTPRINT = 'Tried to create a pad in UNDEFINED, which is not a footprint'


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def main():
    try:
        import kipy  # noqa: F401
        from kipy.board_types import Net, Pad, Track, unwrap
        from kipy.geometry import Vector2
        from kipy.proto.common.commands import editor_commands_pb2 as E
        from kipy.proto.common.types import DocumentSpecifier
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with kicad-python (KiCad's, or the plugin's venv)")
        return 77
    import kicad_ipc_adapter as A
    import kicad_parser as P

    def net(name):
        n = Net()
        n.name = name
        return n

    class KiCad:
        """KiCad 11's side: its items by id, a pad taken only in its own footprint, an unknown item refused."""

        def __init__(self, board):
            self.board, self.sent, self.created = board, [], 0

        def send(self, cmd, answer):
            r = answer()
            if isinstance(cmd, E.CreateItems):
                self.created += len(cmd.items)
                for it in cmd.items:
                    r.created_items.append(E.ItemCreationResult(status=E.ItemStatus(code=E.ItemStatusCode.ISC_OK), item=it))
                return r
            self.sent.append((cmd.header.container.value, len(cmd.items)))
            for any_item in cmd.items:
                it = unwrap(any_item)
                mine, code, why = self.board.items.get(it.id.value), E.ItemStatusCode.ISC_OK, ''
                if isinstance(it, Pad) and (self.board.stubborn or self.board.owner[it.id.value] != cmd.header.container.value):
                    code, why = E.ItemStatusCode.ISC_INVALID_TYPE, NOT_IN_A_FOOTPRINT
                elif mine is None:
                    code, why = E.ItemStatusCode.ISC_NONEXISTENT, f'an item with UUID {it.id.value} does not exist'
                else:
                    mine.proto.CopyFrom(it.proto)
                r.updated_items.append(E.ItemUpdateResult(status=E.ItemStatus(code=code, error_message=why), item=any_item))
            return r

    class Board:
        """Two footprints of two pads and a track of N1; every read hands out copies, as kipy does."""

        def __init__(self, client=True, says_parent=True, stubborn=False):
            self._kicad, self._doc = (KiCad(self), DocumentSpecifier()) if client else (None, None)
            self.stubborn, self.items, self.owner, self.log, self.plain = stubborn, {}, {}, [], []
            for f in ('fp-A', 'fp-B'):
                for i, name in enumerate(('N1', 'N2')):
                    p = Pad()
                    p.proto.id.value, p.number, p.net = f'{f}.{i + 1}', str(i + 1), net(name)
                    p.position = Vector2.from_xy_mm(10 * (f == 'fp-B'), 5 * i)
                    if says_parent and hasattr(p.proto, 'parent'):
                        p.proto.parent.value = f
                    self.items[p.id.value], self.owner[p.id.value] = p, f
            t = Track()
            t.proto.id.value, t.net, t.width = 'track', net('N1'), 200000
            self.items['track'] = t

        def _of(self, kind):
            return [kind(proto=v.proto) for v in self.items.values() if isinstance(v, kind)]

        def get_nets(self): return [net('N1'), net('N2')]                                  # noqa: E704
        def get_pads(self): return self._of(Pad)                                           # noqa: E704
        def get_tracks(self): return self._of(Track)                                       # noqa: E704
        def get_vias(self): return []                                                      # noqa: E704

        def get_footprints(self):
            return [types.SimpleNamespace(id=types.SimpleNamespace(value=f), definition=types.SimpleNamespace(
                pads=[p for p in self.get_pads() if self.owner[p.id.value] == f])) for f in ('fp-A', 'fp-B')]

        def begin_commit(self): self.log.append('begin'); return object()                  # noqa: E702,E704
        def push_commit(self, *_a): self.log.append('push')                                # noqa: E704
        def drop_commit(self, *_a): self.log.append('drop')                                # noqa: E704
        def remove_items(self, _i): pass                                                   # noqa: E704
        def update_items(self, items): self.plain += items                                 # noqa: E704
        def nets(self): return {k: v.net.name for k, v in self.items.items() if isinstance(v, Pad)}   # noqa: E704

    quiet = lambda: contextlib.redirect_stdout(io.StringIO())                               # noqa: E731
    print('1. update_items_checked')
    for says in (True, False):
        b = Board(says_parent=says)
        pads, (t,) = b.get_pads(), b.get_tracks()
        for p in (pads[0], pads[2]):
            p.net = net('N2')
        t.width = 300000
        refused = A.update_items_checked(b, [pads[0], t, pads[2]])
        how = "the pad's own word" if says else 'the footprint that lists it'
        check(f'by {how}: each pad in its footprint, the track in none, all taken',
              not refused and sorted(b._kicad.sent) == [('', 1), ('fp-A', 1), ('fp-B', 1)]
              and b.nets()['fp-A.1'] == b.nets()['fp-B.1'] == 'N2' and b.items['track'].width == 300000, (refused, b._kicad.sent))

    print('2. a pad swap through apply_routing_results')
    pad = lambda n, x, y: types.SimpleNamespace(global_x=x, global_y=y, pad_number=n, component_ref='B', net_id=int(n), uuid=f'fp-B.{n}')   # noqa: E731
    pcb = types.SimpleNamespace(nets={1: P.Net(net_id=1, name='N1'), 2: P.Net(net_id=2, name='N2')},
                                footprints={'B': types.SimpleNamespace(pads=[pad('1', 10, 0), pad('2', 10, 5)])})
    seg = P.Segment(start_x=0, start_y=0, end_x=1, end_y=0, width=0.2, layer='F.Cu', net_id=1)
    swap = {'results': [{'new_segments': [seg]}],
            'pad_swaps': [{'p_net_id': 1, 'n_net_id': 2, 'pad_p': pad('1', 10, 0), 'pad_n': pad('2', 10, 5),
                           'p_stub_positions': set(), 'n_stub_positions': set()}]}
    b = Board()
    with quiet():
        counts = A.apply_routing_results(b, swap, pcb_data=pcb)
    check("the two pads have each other's nets, the other part's are as they were",
          b.nets() == {'fp-A.1': 'N1', 'fp-A.2': 'N2', 'fp-B.1': 'N2', 'fp-B.2': 'N1'}, b.nets())
    check('nothing refused, one undo step', counts.get('rejected') == 0 and b.log == ['begin', 'push'], (counts, b.log))

    print('3. KiCad refuses the pads')
    b, raised = Board(stubborn=True), None
    with quiet():
        try:
            A.apply_routing_results(b, swap, pcb_data=pcb)
        except Exception as e:                                                              # noqa: BLE001
            raised = str(e)
    check("the commit is dropped and says so in KiCad's words", b.log == ['begin', 'drop'] and raised and '2 Pad' in raised
          and NOT_IN_A_FOOTPRINT in raised, (b.log, raised))
    check('no track of it was sent', b._kicad.created == 0, b._kicad.created)

    print('4. a track that is gone')
    b, out = Board(), io.StringIO()
    with contextlib.redirect_stdout(out):
        with A.begin_commit(b, 'a width') as c:
            (t,) = c.tracks()
            del b.items['track']
            t.width = 300000
            c.update(t)
            c.add(A.make_track(c.net_map, 0, 0, 1, 0, 0.2, 'F.Cu', net_name='N1'))
    check('counted and named, the rest of the commit goes through', c.rejections['rejected_by_kind'] == {'Track': 1}
          and 'REFUSED 1' in out.getvalue() and 'does not exist' in out.getvalue() and c.kept('Track', 1) == 1
          and b.log == ['begin', 'push'] and len(A.LAST_REJECTIONS) == 1, (c.rejections, out.getvalue(), b.log))

    print('5. a board with no kipy client')
    b = Board(client=False)
    pads = b.get_pads()[:1]
    check('falls back to update_items', A.update_items_checked(b, pads) == [] and b.plain == pads)

    print('6. teardrops')
    from kipy.board_types import PadTeardropMode, Via
    if not hasattr(Pad(), 'teardrop'):
        print('  (skipped: this kicad-python has no teardrop settings, 0.9 brings them)')
    else:
        b = Board()
        v = Via()
        v.proto.id.value, v.net = 'via', net('N1')
        b.items['via'] = v
        b.get_vias = lambda: b._of(Via)
        on = lambda: sum(i.teardrop.mode == PadTeardropMode.PTM_ENABLED for i in b.items.values() if not isinstance(i, Track))   # noqa: E731
        with quiet():
            first, log, again = A.apply_teardrops(b), list(b.log), A.apply_teardrops(b)
        check('every pad in its footprint and every via, one undo step', first == (4, 1) and on() == 5 and log == ['begin', 'push']
              and sorted(b._kicad.sent[:3]) == [('', 1), ('fp-A', 2), ('fp-B', 2)], (first, on(), log, b._kicad.sent))
        check('the second time there is nothing to do', again == (0, 0), again)
        b = Board()
        b.items['via'], out = v, io.StringIO()
        v.teardrop.mode = PadTeardropMode.PTM_DISABLED
        keep = Via(proto=v.proto)
        b.get_vias = lambda: [Via(proto=keep.proto)]
        with contextlib.redirect_stdout(out):
            got = A.apply_teardrops(b)
        check('a KiCad that does not keep it is named, nothing is counted', got == (0, 0) and 'teardrops not set' in out.getvalue(),
              (got, out.getvalue()))

    print()
    print('ALL OK' if not FAILS else f'{len(FAILS)} FAILED: {FAILS}')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
