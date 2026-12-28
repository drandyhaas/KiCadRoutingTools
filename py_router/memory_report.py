"""Whether a board's DDR memory is routed as it should be: each byte on one layer with its strobe, and every net in time.

ONE LAYER. The bits of a byte are read by its strobe, so a designer leads them all on the strobe's layer: there they run at one speed, beside the same
plane, through vias alike. How late a via makes a signal depends on the layers it begins and ends on, by 20 ps at most, and is not counted here but for its
height; vias that are all the same can be ignored (Micron TN-41-13, page 11). AMD's UG863 (v1.12, 16 June 2026) asks for it: "DQ and DQS signals in the same byte group
should be routed on the same layer". The layers of a net are those that its way between the two chips takes, in turn; the short piece at either end, between
a ball and its via, is none of them (SHORT). A byte with a net on another layer than its strobe, or with one that changes its layer on the way, is a
warning. Addresses and commands are no byte: of them the layers are told, and nothing is warned of.

IN TIME. Each bit arrives within match_lengths.TOLERANCE ps of its strobe, each address within ADDRESSES ps of the clock: with a memory rated 1600 AMD's UG933
allows a DDR3 more than that at its top speed. One that does not is a violation, said with the speeds of a DDR3 that allow for it, or with the limit published for its kind of memory (match_lengths.LIMITS); where the
names of its nets say no kind, that is said, and what is published for others. The same guide wants the clock's way no shorter than a strobe's.

The words are the same wherever they are said: by match_lengths.py after its step, by autoroute.py of the board it ships, in the plugin's Autorouter
tab, and by py_tools/check_memory.py of any board.
"""
from signal_time import EDGE

#: (ps) So much of a net's way at either end is no layer of its own: what is shorter than a sixth of its edge a signal does not notice (H. Johnson and
#: M. Graham, High-Speed Digital Design, 1993, chapter 1). 2.5 mm of an inner layer, 2.8 mm of an outer one
SHORT = EDGE / 6
#: How many of a group's nets out of time are named
NAMED = 12
#: Said once, where there is a warning of the kind: of the layers; of the times, by one limit or by one for the bits and one for the addresses, and what a DDR3 is
#: good for within them; and whose limits those are
WHY_LAYERS = 'LAYERS: on one layer all nets of a byte run at one speed, beside one plane, through vias alike; AMD UG863 asks for it.'
WHY_TIMING = 'TIMING: more than {:g} ps from the strobe, an address from the clock, is a violation'
WHY_TWO = 'TIMING: more than {:g} ps from the strobe, an address more than {:g} from the clock, is a violation'
TOP = ': within that a DDR3 is good for {} Mb/s with a memory rated {} (AMD UG933); what is allowed else is said above'
OTHERS = "The names of its nets do not say what kind of memory it is: the speeds are a DDR3's. AMD's Versal (UG863) allows a bit 100 ps from its strobe with DDR4 and LPDDR4, 50 ps with DDR5."


def layers_of(way, a, b):
    """([the layers a net runs on, in turn], how many vias it takes) on its WAY from its pad A to its pad B"""
    runs = []                               # ([layer, ps])
    for _s, _x, _y, _u, _v, layer, _w, ps in way.pieces:
        if layer is not None and runs and runs[-1][0] == layer:
            runs[-1][1] += ps
        elif layer is not None:
            runs.append([layer, ps])
    # (where the way leaves a pad of one layer on another there is a via in the pad)
    at = [[l for l in p.layers if l.endswith('.Cu')] for p in (a, b)]
    stack = [*(at[0] if len(at[0]) == 1 and '*.Cu' not in at[0] else ()), *(layer for layer, _ps in runs), *(at[1] if len(at[1]) == 1 and '*.Cu' not in at[1] else ())]
    on = runs[1:] if len(runs) > 1 and runs[0][1] <= SHORT else runs
    on = on[:-1] if len(on) > 1 and on[-1][1] <= SHORT else on
    return [layer for layer, _ps in on], sum(x != y for x, y in zip(stack, stack[1:]))


def layers(g, pcb):
    """{'one': the one layer that all nets of a group run on, or None; 'lead': the layer on which its strobe or clock runs farthest; 'nets': {net: [its layers in
    turn, its vias]}} of a match_lengths.Group in ps that has been read"""
    nets, far = {}, {}
    for n in g.nets:
        if g.ways.get(n) is not None:
            nets[pcb.nets[n].name] = its = [*layers_of(g.ways[n], *g.ends[n])]
            for _s, x, y, u, v, layer, *_rest in g.ways[n].pieces if n in g.leads else ():
                if layer in its[0]:
                    far[layer] = far.get(layer, 0.0) + abs(u - x) + abs(v - y)
    every = {layer for on, _vias in nets.values() for layer in on}
    return {'one': next(iter(every)) if len(every) == 1 else None, 'lead': max(sorted(far), key=far.get) if far else None, 'nets': nets}


def read(pcb, board, tolerance=None, before=None):
    """[what match_lengths says of each group] of the DDR memories on PCB, the board as it is in the file BOARD; BEFORE {group: how far its farthest net was from
    its strobe or clock before the lengths were matched}. [] where there is none"""
    import match_lengths as ML
    from signal_time import SignalTime
    groups, times = [g for wave in ML.dram_groups(pcb, board, tolerance) for g in wave], SignalTime(pcb)
    for g in groups:
        g.read(pcb, times)
    said = [ML.said_of(g, pcb) for g in groups]
    ML.clocks_and_strobes(groups, said)
    for g in said:
        g['worst'][0] = (before or {}).get(g['name'], g['worst'][1])
    return said


def _by_layers(nets, between='; '):
    """'A, B on L1 (2 vias); C on L1 then L2 (3 vias)' of NETS {net: [its layers in turn, its vias]}"""
    its = {}
    for net, (on, vias) in sorted(nets.items()):
        its.setdefault((len(on), tuple(on), vias), []).append(net)
    return between.join(f"{', '.join(who)} on {' then '.join(on)} ({_vias(vias)})" for (_n, on, vias), who in sorted(its.items()))


def _vias(*counts):
    its = sorted(set(counts))
    return 'no via' if its == [0] else f"{' and '.join(map(str, its))} via{'' if its == [1] else 's'}"


def layers_in_words(g):
    """on which layers the nets of a group run, in a few words"""
    its = {}
    for on, _vias in g['layers']['nets'].values():
        at = on[0] if len(set(on)) == 1 else ''
        its[at] = its.get(at, 0) + 1
    return f"all on {g['layers']['one']}" if g['layers']['one'] else ', '.join(
        f"{k} on {at}" if at else f"{k} from layer to layer" for at, k in sorted(its.items(), key=lambda t: (not t[0], -t[1], t[0])))


def how_far_off(d):
    """by how much a net is out of its group's limits, in words"""
    return f"{abs(d['ps']):.0f} ps ({abs(d['mm']):.1f} mm) too " + ('late' if d['ps'] > 0 else 'early')


def _layers_line(g):
    """a byte that is not on one layer: its strobe, how many nets run with it, and the others"""
    at, nets = g['layers']['lead'], g['layers']['nets']
    own = {n: nets[n] for n in g['lead']['nets'] if n in nets}
    alike = {n for n, (on, _v) in nets.items() if on == [at] and n not in own}
    if own and all(on == [at] for on, _v in own.values()):
        strobe = f"its strobe on {at} ({_vias(*(v for _on, v in own.values()))}) with {len(alike)} of the {len(nets) - len(own)} other nets"
    else:
        strobe = f"its strobe {_by_layers(own, ' and ')}, {len(alike)} of the {len(nets) - len(own)} other nets on {at}" if own else 'no strobe among its nets'
    rest = _by_layers({n: its for n, its in nets.items() if n not in own and n not in alike})
    return f"{len({layer for on, _v in nets.values() for layer in on})} layers, {strobe}" + (f'; {rest}' if rest else '')


def _limit(g):
    """how many ps from its strobe or clock a net of the group may arrive"""
    return (g['window'][1] - g['window'][0]) / 2


def _timing_line(g):
    """the nets of a group that arrive farther from its strobe or clock than they may, the farthest first"""
    from match_lengths import good_for_words
    limit, left = _limit(g), sorted(g['left'].items(), key=lambda t: -abs(t[1]['ps']))
    was = f" ({g['worst'][0]:.0f} before their lengths were matched)" if g['worst'][0] - g['worst'][1] > 0.5 else ''
    return (f"{len(left)} of {g['nets'] - g['open']} nets more than {limit:g} ps from " + (f"the {g['lead']['is']}, the farthest {g['worst'][1]:.0f} ps{was}: {good_for_words(g)}" if g['lead']['nets']
                                                                                           else f"one another (no {g['lead']['is']} among them)")
            + f'; beyond the {limit:g} ps: ' + ', '.join(f'{n} {how_far_off(d)}' for n, d in left[:NAMED]) + (f' and {len(left) - NAMED} more' if len(left) > NAMED else ''))


def verdict(groups):
    """(whether all is good, [what is said of it, line by line]) of the DDR groups in what match_lengths says of a board's GROUPS; (True, []) without a DDR"""
    from match_lengths import ALLOWED, LIMITS, clock_first
    its = [g for g in groups if 'layers' in g]
    if not its:
        return True, []
    most = {'strobe': None, 'clock': None}          # (the limit of the bits, and of the addresses)
    most.update((g['lead']['is'], _limit(g)) for g in its if g['window'][1] is not None)
    limits = sorted({v for v in most.values() if v is not None})
    limit, top = min(limits, default=0.0), max(ALLOWED['strobe'])
    rated = next((m for m in sorted(ALLOWED['strobe'][top]) if limits and all(v is None or v <= ALLOWED[by][top][m] for by, v in most.items())), None)
    bytes_, nets, open_ = [g for g in its if g['lead']['is'] == 'strobe'], sum(g['nets'] - g['open'] for g in its), sum(g['open'] for g in its)
    apart, late = [g for g in bytes_ if g['layers']['nets'] and not g['layers']['one']], [g for g in its if g['left']]
    clock = {g['name']: -g['lead']['after_strobes_ps'] for g in its if g['lead'].get('after_strobes_ps', 0.0) < -max(limit, LIMITS.get(g['memory'], (0,))[-1])}
    # (the first line short enough for the plugin's tab: the counts, the nets below)
    said = [f"{len(apart)} of {len(bytes_)} byte{'' if len(bytes_) == 1 else 's'} not on one layer" if apart else 'each byte on one layer with its strobe'] if bytes_ else []
    said += [f"{sum(len(g['left']) for g in late)} of {nets} nets out of time" if late else 'every net in time'] if nets else []
    said += ['the clock before a strobe'] if clock else []
    said += [f"{open_} net{'' if open_ == 1 else 's'} not joined"] if open_ else []
    if not (apart or late or clock or open_):
        return True, [f"DDR memory: SUCCESS, {', '.join(said)} (" + (f"bits within {most['strobe']:g} ps, addresses within {most['clock']:g}" if len(limits) > 1 else f'within {limit:g} ps')
                      + (f': good for a DDR3 at {top} Mb/s with a memory rated {rated}, AMD UG933)' if rated else ')')]
    out = [f"DDR memory: WARNING, {', '.join(said)}"]
    out += [f"  LAYERS {g['name']}: {_layers_line(g)}" for g in apart]
    for g in its:
        out += [f"  TIMING {g['name']}: {_timing_line(g)}"] if g in late else []
        out += [f"  TIMING {g['name']}: the clock arrives {clock[g['name']]:.0f} ps before a strobe; {clock_first(g)}"] if g['name'] in clock else []
    out += ['  ' + WHY_LAYERS] if apart else []
    out += ['  ' + (WHY_TWO.format(most['strobe'], most['clock']) if len(limits) > 1 else WHY_TIMING.format(limit)) + (TOP.format(top, rated) if rated else '') + '.'] if late or clock else []
    return False, out + (['  ' + OTHERS] if late and not all(g['memory'] for g in late) else [])
