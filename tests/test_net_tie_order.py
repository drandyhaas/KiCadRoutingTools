#!/usr/bin/env python3
"""Tracks at a net tie get a uuid that KiCad's DRC accepts them with.

KiCad asks for a footprint's net tie only at the later of a track and a pad in
the order of their uuids: a track whose uuid sorts after the tied pad's is
reported as a short of two nets, on the same copper (py_router/net_tie_order.py,
measured on six versions). Uuids are random, so every second such contact was.

  1. `uuid_before`: random, and before the uuid asked about, however low that is.
  2. `put_first` on a shunt whose sense pad stands on its supply pad
     (test_1737's board): the landing track gets a uuid before the supply pad's,
     a group that holds it still does, and no other uuid of the file changes. A
     track of the tied net elsewhere, and one that sorts before already, keep
     theirs.
  3. kicad-cli (skipped without it) reports the board as it was and not as it is.
  4. route.py and pull_straight's writer ship their boards so: the supply pad's
     uuid is as low as `00000001-..`, so no random one comes before it.
  5. A board without a net tie is not read twice, and not written.

    python3 -X utf8 tests/test_net_tie_order.py
"""
import contextlib
import io
import os
import re
import sys
import tempfile

TESTS = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TESTS)
sys.path[:0] = [TESTS, os.path.join(REPO, 'py_router'), os.path.join(REPO, 'rust_router')]
import test_1737_net_tie_landing_order as shunt  # noqa: E402
from kicad_parser import parse_kicad_pcb  # noqa: E402
from net_tie_order import put_first, uuid_before  # noqa: E402
from run_utils import check as run  # noqa: E402

LOW = '00000001-0000-4000-8000-000000000001'
FAILS = []


def check(name, cond, detail=''):
    print(f"  [{'ok' if cond else 'FAIL'}] {name}" + (f"  ({detail})" if detail and not cond else ''))
    if not cond:
        FAILS.append(name)


def uuids(path):
    with open(path, encoding='utf-8') as fh:
        return re.findall(r'"([0-9a-f]{8}-[0-9a-f-]{27})"', fh.read())


def quiet(what, *args):
    with contextlib.redirect_stdout(io.StringIO()):
        return what(*args)


def main():
    print('1. a uuid before another')
    for u in ('f0000000-0000-4000-8000-000000000003', LOW, '00000000-0000-4000-8000-0000000000ff'):
        its = {uuid_before(u) for _ in range(200)}
        check(f'before {u}', all(v < u and re.fullmatch(r'[0-9a-f]{8}(-[0-9a-f]{4}){3}-[0-9a-f]{12}', v) for v in its) and len(its) > 50)
    with tempfile.TemporaryDirectory() as td:
        print('2. the tracks at the tie, and no others')
        far = 'e0000000-0000-4000-8000-000000000009'
        path = shunt.board(td, 'nested', shunt.AFTER)
        with open(path, encoding='utf-8') as fh:
            text = fh.read()
        text = text.replace('  (gr_rect', f'  (segment (start 2 2) (end 4 2) (width 0.1) (layer "F.Cu") (net 2) (uuid "{far}"))\n'
                            f'  (group "g" (uuid "20000000-0000-4000-8000-00000000000a") (members "{shunt.AFTER}"))\n  (gr_rect', 1)
        with open(path, 'w', encoding='utf-8') as fh:
            fh.write(text)
        before, n = uuids(path), quiet(put_first, path)
        after = uuids(path)
        new = {b for a, b in zip(before, after) if a != b}
        check('one track', n == 1 and {a for a, b in zip(before, after) if a != b} == {shunt.AFTER}, f'{n}, {new}')
        # Mutation: the block's own uuid alone -- the group loses its member.
        check('...named alike wherever the file names it', len(new) == 1 and after.count(next(iter(new))) == before.count(shunt.AFTER) == 2, new)
        check("...before the supply pad's", all(u < shunt.PARTNER_UUID for u in new))
        check('...and nothing more to do', quiet(put_first, path) == 0)
        other = shunt.board(td, 'nested', shunt.BEFORE)
        was = open(other, encoding='utf-8').read()
        check('one that sorts before already stays', quiet(put_first, other) == 0 and open(other, encoding='utf-8').read() == was)

        cli = shunt.kicad_cli()
        print('3. KiCad' + ('' if cli else ': kicad-cli not found, skipped'))
        if cli:
            check('reports the board as it was', bool(shunt.kicad_items(cli, shunt.board(td, 'straddle', shunt.AFTER))))
            path = shunt.board(td, 'straddle', shunt.AFTER)
            quiet(put_first, path)
            check('...and accepts it now', not shunt.kicad_items(cli, path))

        print('4. the steps that lay tracks')
        # (a part to route from, the shunt's supply pad as low as no random uuid is)
        path = shunt.board(td, 'nested', shunt.BEFORE)
        with open(path, encoding='utf-8') as fh:
            text = fh.read().replace(shunt.PARTNER_UUID, LOW)
        text = re.sub(r'  \(segment .*\n', '', text).replace('  (gr_rect', '''  (footprint "test:one" (layer "F.Cu")
    (uuid "20000000-0000-4000-8000-00000000000b")
    (at 10 5)
    (property "Reference" "J1" (at 0 -2 0) (layer "F.SilkS") (uuid "20000000-0000-4000-8000-00000000000c"))
    (attr smd)
    (pad "1" smd rect (at 0 0) (size 0.5 0.5) (layers "F.Cu") (net 2 "SENSE") (uuid "30000000-0000-4000-8000-00000000000d"))
  )
  (gr_rect''', 1)
        bare, routed, straight = (os.path.join(td, f'{n}.kicad_pcb') for n in ('bare', 'routed', 'straight'))
        with open(bare, 'w', encoding='utf-8') as fh:
            fh.write(text)
        run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'py_router', 'route.py'), bare, routed, '--nets', 'SENSE',
             '--track-width', '0.1', '--clearance', '0.1', '--layers', 'F.Cu', 'B.Cu'], accept=True)

        def at_tie(p):
            b = quiet(parse_kicad_pcb, p)
            return [s for s in b.segments if max(s.start_y, s.end_y) > 9.8]
        its = at_tie(routed)
        # Mutation: no `put_first` when route.py ships -- a random uuid, after the pad's.
        check('route.py: the track that lands on the shunt sorts before its pad', its and all(s.uuid < LOW for s in its), [s.uuid for s in its])
        from pull_straight import write_tracks
        b = quiet(parse_kicad_pcb, routed)
        quiet(write_tracks, routed, straight, b, list(b.segments), list(b.segments))
        its = at_tie(straight)
        check("pull_straight's and match_lengths' writer: so too", its and all(s.uuid < LOW for s in its), [s.uuid for s in its])

        print('5. a board without a net tie')
        plain = os.path.join(td, 'plain.kicad_pcb')
        with open(plain, 'w', encoding='utf-8') as fh:
            fh.write(shunt.BOARD.replace('(net_tie_pad_groups "1, 2")', '').format(
                partner=LOW, sense_y=0, land_y=10.0, seg=shunt.AFTER, shape='rect', rratio=''))
        os.utime(plain, (1, 1))
        check('stays as it is', quiet(put_first, plain) == 0 and os.path.getmtime(plain) == 1)
    print('FAILED ' + '; '.join(FAILS) if FAILS else 'ALL PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
