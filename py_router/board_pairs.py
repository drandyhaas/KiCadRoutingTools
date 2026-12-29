"""WHICH NETS OF A BOARD ARE DIFFERENTIAL PAIRS: the one answer that every step asks (`board_pairs`).

1. WHAT IS ON RECORD goes first (circuit_record, the kind 'pair'). An agent has read the circuit and the datasheets: exactly those are the pairs then,
   whatever their nets are called, or the board has none.

2. WITHOUT A RECORD, as when autoroute.py runs by itself, the board file tells:
   - the names of the two nets (net_queries.extract_diff_pair_base);
   - a net class that holds nothing but couples of nets, the sign anywhere in their names: whoever made it has said so (net_queries.board_class_pairs);
   - two names that differ in one sign, wherever it stands in them, IF the two go to pins of one part that say pair as well
     (net_queries.near_miss_diff_pairs: SSTXP1 and SSTXN1, USBDP and USBDM);
   - a clock or a strobe and the net spelled as its complement (`_complements`: CK and ~{CK});
   less the couples that are none for all their names (`_why_none`).

WHY NAMES ARE NOT ENOUGH. A + and a - are how the poles of a supply, of a battery and of a charge pump's capacitor are called as well. Laid as a pair, as
narrow as a fast one and side by side, such lines carry their current badly or are held together for nothing. What tells them is what they stand on: their
parts and their pins. That both lines go to the same two parts tells no pair: a motor's winding does so too. To ask for the pins of an interface would cost
a third of the true pairs, whose symbols say nothing.

A couple that is no pair is NAMED WITH ITS REASON (`BoardPairs.none`), and its nets are routed as single lines. Whoever names the two nets themselves, no
pattern, in a call of the pair step gets them laid as a pair all the same (net_queries.find_differential_pairs).
"""
import os
import re
from typing import Dict, Iterable, List, NamedTuple, Optional, Tuple


class BoardPair(NamedTuple):
    p: str                      # the net of the positive line
    n: str                      # ...and of the other
    base: str                   # what the pair is called: --nets takes it, the log says it
    why: str                    # what tells it; of a couple that is none, why not


class BoardPairs(NamedTuple):
    pairs: Tuple[BoardPair, ...]
    none: Tuple[BoardPair, ...]
    recorded: bool              # an agent said so (circuit_record)


#: A battery's poles, by the names of the two nets less their signs
_BATTERY = re.compile(r'(^|[^A-Z])(V?BAT(T(ERY)?)?|PACK|CELL_?\d*)$')
#: ...and by the part they stand on: its library's name or its value
_BATTERY_PART = re.compile(r'BATTERY|18650|21700', re.I)
#: The pins of two nets that hold a level each: the resistors by which a bank of an FPGA calibrates its outputs, and what a converter or an amplifier
#: senses its own output by
_LEVEL_PIN = re.compile(r'(^|_)VR[PN](_\d+)?$|^FB[A-Z]?\d*[PN+-](_\d+)?$', re.I)
#: A numbered output of a driver: OUT1, AOUT2, BO1. The driver of a pair names the side on its pins (OUT+, TXP); that of a motor or a coil numbers them.
#: (KiCad 10 writes the pin's number behind the function: OUT1_3)
_NUMBERED_OUT = re.compile(r'^([A-D]?_?O(?:UT)?_?)(\d)(_\d+)?$', re.I)


def _why_none(pcb, p, n, base) -> Optional[str]:
    """Why the two nets P and N, named as a pair (BASE: the name less the signs), are none; None where they may be one"""
    from kicad_parser import non_aperture_pads
    from list_nets import _is_two_terminal_resonator_pair
    from small_supplies import passes_on
    if _is_two_terminal_resonator_pair(pcb, {x.name: x for x in (p, n)}, p.name, n.name):
        return 'the two ends of a crystal'
    if _BATTERY.search(base.rsplit('/', 1)[-1].strip('_-.').upper()):
        return "a battery's poles, by their names"
    pads_of = {ref: non_aperture_pads(pcb.footprints[ref]) for x in (p, n) for ref in {q.component_ref for q in x.pads} if ref in pcb.footprints}
    ends = {ref: pads for ref, pads in pads_of.items() if len(pads) > 1}        # (a part of one pad, a test point, is no end of a line)
    pins = sorted((q.component_ref, q.pinfunction or '', (q.pintype or '').split('+')[0]) for x in (p, n) for q in x.pads if q.component_ref in ends)
    for ref, pin, what in pins:
        if what in ('power_in', 'power_out') and pin[:1] in ('V', 'v'):
            return f"the pin {pin} of {ref} is a supply's"
        if _LEVEL_PIN.search(pin):
            return f'the pin {pin} of {ref} holds a level'
    on = [{q.component_ref for q in x.pads if q.component_ref in ends} for x in (p, n)]
    for ref in sorted(on[0] & on[1]):
        two = [{m.groups()[:2] for q in x.pads if q.component_ref == ref for m in [_NUMBERED_OUT.match(q.pinfunction or '')] if m} for x in (p, n)]
        if [len(its) for its in two] == [1, 1] and two[0] != two[1]:
            return f"{' and '.join(''.join(next(iter(its))) for its in two)} of {ref} are two outputs of a driver, not the two sides of one: a motor or a coil hangs on them"
    for ref in sorted(on[0] | on[1]):
        fp = pcb.footprints[ref]
        if re.match(r'K\d', ref):
            return f'the relay {ref} stands on them'
        if re.match(r'BT\d', ref) or _BATTERY_PART.search(f"{fp.footprint_name or ''} {getattr(fp, 'value', '') or ''}"):
            return f'the battery {ref} stands on them'
        if re.match(r'(LS|SP)\d', ref) and ref in on[0] & on[1]:
            return f'the loudspeaker {ref} hangs on the two'
        # (one that a current is measured by: no pair's, it would short the two. One with pads of its own for the lines that measure stands on more nets)
        if re.match(r'R\d', ref) and ref in on[0] & on[1] and len({q.net_id for q in ends[ref] if q.net_id}) == 2 and passes_on(fp):
            return f'the resistor {ref}, {fp.value}, joins the two: what comes in at the one goes out at the other'
        if re.match(r'C\d', ref) and len(ends[ref]) == 2 and on[0] == on[1] and len(on[0]) == 2:
            return f"the capacitor {ref} lies across the two, and only {next(iter(on[0] - {ref}))} stands on them besides"
    return None


def _complements(pcb, nets) -> List[Tuple[str, str]]:
    """[(net, its complement)]: a clock or a memory's strobe and the net spelled as its complement, the same name under a bar or with a hash (CK and ~{CK},
    CK0 and CK#0), which runs between THE SAME TWO PARTS. The mark alone says nothing, every signal that is active low has it (RESET and ~{RESET})"""
    from fast_nets import link_of_nets
    at = lambda name: {q.component_ref for q in nets[name].pads}         # noqa: E731
    out = {}
    for name in sorted(nets):
        plain = re.sub(r'~\{([^{}]*)\}', r'\1', name).replace('#', '')
        if plain != name and plain in nets and plain not in out and len(at(plain) & at(name)) > 1 \
                and link_of_nets(pcb, [nets[plain].net_id, nets[name].net_id]) in ('a clock', "a memory's strobe or clock"):
            out[plain] = name
    return list(out.items())


def _called(p, n, taken) -> str:
    """What a pair is called that the ends of its names do not tell: the name of P without the sign in which N's differs, or the two names together where
    they differ in more; none that is in TAKEN"""
    p, n = (re.sub(r'^Net-\((.*?)(-Pad\w+)?\)$', r'\1', name) for name in (p, n))      # (KiCad's own name for a net, without its frame)
    i = next((i for i, (a, b) in enumerate(zip(p, n)) if a != b), min(len(p), len(n)))
    sign = i < len(p) and p[i] in 'Pp+' and p[i + 1:] == n[i + 1:]
    base = p[:i].rstrip('_-.') + p[i + 1:] if sign else p if re.sub(r'[~{}#]', '', n) == p else f"{p}~{n.rsplit('/', 1)[-1]}"
    while not base or base.endswith('/') or base in taken:
        base += '~'
    return base


def pairs_by_name(names: Iterable[str]) -> List[BoardPair]:
    """The couples among NAMES that the names alone tell, in their order: two nets pair within one convention alone, /CLK+ with /CLK-, never with /CLK_N"""
    from net_queries import extract_diff_pair_base
    halves: Dict[tuple, Dict[bool, str]] = {}           # {(base, convention): {is the positive one: net}}
    for name in names:
        got = extract_diff_pair_base(name)
        if got:
            halves.setdefault((got[0], got[2]), {})[got[1]] = name
    return [BoardPair(two[True], two[False], base, 'their names') for (base, _convention), two in halves.items() if len(two) == 2]


def _read(pcb) -> BoardPairs:
    from circuit_record import on_record
    from net_queries import board_class_pairs, near_miss_diff_pairs
    nets = {}
    for net in pcb.nets.values():
        if net.name and net.net_id:
            nets.setdefault(net.name, net)
    named = {frozenset((q.p, q.n)): q for q in pairs_by_name(nets)}
    taken = set(nets) | {q.base for q in named.values()}

    record = on_record(pcb, 'pair')
    if record is not None:
        pairs = {}
        for p, n in (row['nets'] for row in record):
            has = named.get(frozenset((p, n)))
            pairs[frozenset((p, n))] = BoardPair(p, n, has.base if has else _called(p, n, taken), f'on record ({record.by})')
            taken.add(pairs[frozenset((p, n))].base)
        return BoardPairs(tuple(pairs.values()), tuple(q._replace(why=f'the record of the board does not have it ({record.by})') for two, q in named.items() if two not in pairs), True)

    is_else = {}                                        # {net: why}: what the record says a net is that is no line of a pair
    for kind, what in (('power_output', 'the output of a power stage'), ('supply_line', "a supply's line")):
        for row in on_record(pcb, kind) or ():
            is_else.update({name: f'{name} is {what}, on record' for name in row['nets']})
    pairs, none = [], []
    for q in named.values():
        why = is_else.get(q.p) or is_else.get(q.n) or _why_none(pcb, nets[q.p], nets[q.n], q.base)
        (none if why else pairs).append(q._replace(why=why) if why else q)
    lines = {x for q in named.values() for x in (q.p, q.n)} | set(is_else)
    path = getattr(pcb, 'source_path', '') or ''
    more = [(g['p'], g['n'], f"their net class {g['class']}, which holds nothing but pairs") for g in (board_class_pairs(path, nets) if path else ())]
    more += [(m['p'], m['n'], f"their names and the pins {m['at'][1]} and {m['at'][2]} of {m['at'][0]}") for m in near_miss_diff_pairs(pcb)]
    more += [(p, n, 'a clock or strobe and its complement, between the same parts') for p, n in _complements(pcb, nets)]
    for p, n, why in more:
        if not {p, n} & lines and p in nets and n in nets:
            pairs.append(BoardPair(p, n, _called(p, n, taken), why))
            taken.add(pairs[-1].base)
            lines |= {p, n}
    return BoardPairs(tuple(pairs), tuple(none), False)


def board_pairs(pcb_data) -> BoardPairs:
    """The differential pairs of the board PCB_DATA, and the couples of nets that are none for all their names, each with what tells it. Read once for a
    board as it stands: its nets, its project's file and, where it is open in KiCad, its records"""
    from protected_nets import pro_path_for_board, read_circuit_for_pcb_data
    path = getattr(pcb_data, 'source_path', '') or ''
    pro = pro_path_for_board(path) if path else ''
    live = callable(getattr(pcb_data, 'live_records_provider', None))
    stands = (path, os.stat(pro).st_mtime_ns if pro and os.path.exists(pro) else None, len(pcb_data.nets), repr(read_circuit_for_pcb_data(pcb_data)) if live else None)
    had = pcb_data.__dict__.get('_board_pairs')
    if had is None or had[0] != stands:
        had = pcb_data.__dict__['_board_pairs'] = (stands, _read(pcb_data))
    return had[1]
