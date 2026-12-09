#!/usr/bin/env python3
"""A net's own name selects that net alone (net_queries.named_net).

Two nets may end in one name: a global label ENABLE and a sheet's
TEST/ENABLE, a board GND and a sheet-local /Expansion/GND that is a separate
two-pad net. #493's pattern rule takes a name with no sheet path for every
sheet's net ending in it, so neither could be selected alone: `--nets ENABLE`
also routed TEST/ENABLE, and `'*' '!GND'` left /Expansion/GND unrouted. With
the board's names, a literal that IS a net's whole name names that net alone;
a name no net carries whole keeps #493's reach. Checks:

  1. named_net answers the one net, and nothing for a wildcard, a path or a
     name no net carries whole;
  2. net_pattern_matches / matches_net_filter with the board's names;
  3. #1641's bracket rule still holds beside it ('D[3]' is not 'D3');
  4. expand_net_patterns selects the net alone and names the namesakes;
  5. the board's ground is its own GND, never a sheet's namesake by net id;
  6. an auto-named pair keeps its part's reference: two chips' USB_D+/USB_D-
     never pair across, and Net-(U1-P)/Net-(U1-N) is still no pair (#1456);
  7. short_net_names never gives two nets one short name;
  8. the hands-off set a step's negations make (protected_nets.negated_net_names)
     reads the same rule as its selection: '*' '!GND' routes /Expansion/GND,
     so it is not hands-off;
  9. literal_net_pattern's spelling of a name ('D[[]3]') names that net as the
     name itself does, so the fanouts and route_diff, which hand names on
     that way, select what route.py selects;
 10. account_net_patterns accounts a literal as matches_net_filter selects it;
 11. the pairs a step's patterns select (diff_pairs_selected, which the GUI
     plan executor calls) are route_diff's: a pair's own base selects that
     pair alone;
 12. route_diff's engine reads a name that is a board net as that net alone
     and a glob an engine caller passes as a glob (route_diff._pair_patterns).

    python3 tests/test_net_names_select_alone.py
"""
import contextlib
import io
import os
import sys

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(TESTS_DIR), 'py_router'))
sys.path.insert(0, TESTS_DIR)

from net_queries import (named_net, net_pattern_matches, matches_net_filter,  # noqa: E402
                         expand_net_patterns, resolve_gnd_net_id, extract_diff_pair_base,
                         short_net_names, board_net_names, literal_net_pattern,
                         literal_net_patterns, account_net_patterns, diff_pairs_selected,
                         find_differential_pairs)
from protected_nets import negated_net_names                                   # noqa: E402
from synth import make_net, make_pad, make_pcb                                 # noqa: E402

FAILED = []


def check(label, got, want):
    ok = got == want
    print(f"  [{'ok' if ok else 'FAIL'}] {label}" + ('' if ok else f': got {got!r}, want {want!r}'))
    if not ok:
        FAILED.append(label)


def board(names, pads=None):
    """A board of nets NAMES (ids from 1); PADS: {name: pad count}, default 2."""
    nets, by_net = {}, {}
    for i, n in enumerate(names, 1):
        k = (pads or {}).get(n, 2)
        ps = [make_pad(i, 10.0 * i, 5.0 * j, ref=f'R{i}', num=str(j + 1), net_name=n) for j in range(k)]
        nets[i] = make_net(i, n, pads=ps)
        by_net[i] = ps
    return make_pcb(nets=nets, pads_by_net=by_net)


def main():
    names = {'ENABLE', '/TEST/ENABLE', 'GND', '/Expansion/GND', '/Analog/AGND'}

    print('1. named_net:')
    check('a whole name is that net', named_net('ENABLE', names), 'ENABLE')
    check('a name no net carries whole names none', named_net('RESET', names | {'/IO1/RESET'}), None)
    check('a wildcard names none', named_net('EN*', names), None)
    check('a path names none (a full name is exact already)', named_net('/TEST/ENABLE', names), None)
    check('without the board, none', named_net('ENABLE', None), None)

    print('2. the matchers with the board\'s names:')
    check("'ENABLE' takes ENABLE", net_pattern_matches('ENABLE', 'ENABLE', names), True)
    check("'ENABLE' does not take /TEST/ENABLE", net_pattern_matches('/TEST/ENABLE', 'ENABLE', names), False)
    check("...as it did without the board's names", net_pattern_matches('/TEST/ENABLE', 'ENABLE'), True)
    gnd_only_sheets = {'/GND', '/Analog/GND'}
    check("'GND', no net of that whole name: every sheet's GND (#493)",
          [n for n in sorted(gnd_only_sheets) if net_pattern_matches(n, 'GND', gnd_only_sheets)],
          ['/Analog/GND', '/GND'])
    check("'*' '!GND' keeps the separate /Expansion/GND",
          matches_net_filter('/Expansion/GND', ['*', '!GND'], names), True)
    check("...and drops GND", matches_net_filter('GND', ['*', '!GND'], names), False)

    print('3. #1641 beside it:')
    bus = {'D[3]', 'D3'}
    check("'D[3]' takes D[3]", net_pattern_matches('D[3]', 'D[3]', bus), True)
    check("'D[3]' does not take D3", net_pattern_matches('D3', 'D[3]', bus), False)
    sheet_bus = {'/S/D[3]', 'D3'}
    check("'D[3]' takes a sheet's /S/D[3] when no net is D[3] whole",
          net_pattern_matches('/S/D[3]', 'D[3]', sheet_bus), True)
    check("...and still not D3", net_pattern_matches('D3', 'D[3]', sheet_bus), False)

    print('4. expand_net_patterns:')
    pcb = board(['ENABLE', '/TEST/ENABLE', 'VCC'])
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        got = expand_net_patterns(pcb, ['ENABLE'])
    check("['ENABLE'] selects ENABLE alone", sorted(got), ['ENABLE'])
    check('...and names the namesake it left', '/TEST/ENABLE' in out.getvalue(), True)
    check("board_net_names holds both", sorted(board_net_names(pcb)), ['/TEST/ENABLE', 'ENABLE', 'VCC'])

    print('5. the board\'s ground:')
    # the sheet-local namesake has the LOWER net id and fewer pads
    pcb = board(['/Expansion/GND', '/GND', 'VCC'], pads={'/Expansion/GND': 2, '/GND': 40})
    check('the least deep sheet path, then the most pads', resolve_gnd_net_id(pcb), (2, '/GND'))
    check('an explicit name exactly first', resolve_gnd_net_id(pcb, '/Expansion/GND'), (1, '/Expansion/GND'))

    print('6. auto-named pairs keep their part:')
    a = extract_diff_pair_base('Net-(U12-GPIO19/USB_D+)')
    b = extract_diff_pair_base('Net-(U12-GPIO20/USB_D-)')
    c = extract_diff_pair_base('Net-(U13-GPIO19/USB_D+)')
    check("one chip's USB_D+ / USB_D- share a base", a and b and a[0] == b[0], True)
    check("...opposite polarities", (a[1], b[1]) if a and b else None, (True, False))
    check("another chip's USB_D+ has its own base", a and c and a[0] != c[0], True)
    check("Net-(U1-a/P) is no '-P' half (#1456)", extract_diff_pair_base('Net-(U1-a/P)'), None)

    print('7. short names:')
    sn = short_net_names(board(['ENABLE', '/TEST/ENABLE', '/DDR/SDQ5']))
    check('two nets ending in one name are named in full', (sn['ENABLE'], sn['/TEST/ENABLE']),
          ('ENABLE', '/TEST/ENABLE'))
    check('a net alone of its kind is its last part', sn['/DDR/SDQ5'], 'SDQ5')
    check('no two nets share a short name', len(set(sn.values())), len(sn))

    # 8. the hands-off set reads the selection's rule
    check("'*' '!GND' makes GND hands-off, not /Expansion/GND",
          negated_net_names(['*', '!GND'], names), {'GND'})
    check("...and a name no net carries whole still reaches every sheet's (#493)",
          negated_net_names(['*', '!RESET'], {'/IO1/RESET', '/MCU/RESET', 'X'}), {'/IO1/RESET', '/MCU/RESET'})

    # 9. a name handed on as a literal names what the name names
    both = {'D[3]', '/S/D[3]', 'D3'}
    check("named_net('D[[]3]') is D[3]", named_net(literal_net_pattern('D[3]'), both), 'D[3]')
    check("...a net named with a glob character too ('A[*]' is A*)", named_net('A[*]', {'A*', '/S/A*'}), 'A*')
    check("...but an escape beside a real glob names none", named_net('D[[]*', both), None)
    lit = literal_net_patterns(['D[3]'], both)
    check("the fanouts' literal of 'D[3]' does not take /S/D[3]", matches_net_filter('/S/D[3]', lit, both), False)
    check("...takes D[3]", matches_net_filter('D[3]', lit, both), True)
    check("...as route.py's 'D[3]' does", matches_net_filter('/S/D[3]', ['D[3]'], both), False)
    ex = literal_net_patterns(['*', '!D[3]'], both)
    check("'*' '!D[3]' through the fanouts' literal keeps /S/D[3]", matches_net_filter('/S/D[3]', ex, both), True)
    sheet = {'/S/D[3]', 'D3'}
    check("...and with no D[3] whole, the literal reaches the sheet's (#493)",
          matches_net_filter('/S/D[3]', literal_net_patterns(['D[3]'], sheet), sheet), True)

    # 10. accounting agrees with the selection
    pcb = board(['ENABLE', '/TEST/ENABLE', 'VCC'])
    check("account_net_patterns(['ENABLE']) names ENABLE alone",
          account_net_patterns(['ENABLE'], pcb)[1], {'ENABLE': ['ENABLE']})

    # 11. the GUI plan executor's pairs are route_diff's
    pcb = board(['USB_D+', 'USB_D-', '/IO1/USB_D+', '/IO1/USB_D-', 'X'])
    pairs = lambda d: sorted((p.p_net_name, p.n_net_name) for p in d.values())   # noqa: E731
    check("a pair's own base selects that pair alone", pairs(diff_pairs_selected(pcb, ['USB_D'])),
          [('USB_D+', 'USB_D-')])
    check("a half's own name selects its pair alone", pairs(diff_pairs_selected(pcb, ['USB_D+'])),
          [('USB_D+', 'USB_D-')])
    check("a glob selects both", pairs(diff_pairs_selected(pcb, ['*USB_D*'])),
          [('/IO1/USB_D+', '/IO1/USB_D-'), ('USB_D+', 'USB_D-')])
    # 12. the engine's pair patterns
    import route_diff
    bus = board(['D[3]+', 'D[3]-', 'D3+', 'D3-', 'DPA_0_P', 'DPA_0_N'])
    pp = route_diff._pair_patterns(bus, ['DPA_*'])
    check("a glob an engine caller passes stays a glob", pairs(find_differential_pairs(bus, pp)),
          [('DPA_0_P', 'DPA_0_N')])
    pp = route_diff._pair_patterns(bus, ['D[3]+', 'D[3]-'])
    check("a bracketed net's own names select its pair alone", pairs(find_differential_pairs(bus, pp)),
          [('D[3]+', 'D[3]-')])
    check("'*' selects every pair, as the panel lists them",
          pairs(diff_pairs_selected(pcb, ['*'])), pairs(find_differential_pairs(pcb, ['*'])))

    if FAILED:
        print(f'{len(FAILED)} FAILED: ' + '; '.join(FAILED))
        return 1
    print('ALL PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
