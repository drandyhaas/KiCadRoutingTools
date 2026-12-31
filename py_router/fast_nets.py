"""Which differential pairs of a board are fast: by what they are called, and by what the board's records say of them.

BY NAME. A designer names a net after the link it belongs to (`/PCIE_TX0_P`, `CSI_CLK_N`), the maker of a part names its pins so (`PERp0`, `TXRXM_D`),
and a connector that is made for one link says it as well (HDMI, SATA). Any of the three tells (link_of); this is the one place that knows the names. A pair
that does without two lines of one length is told by none of them, or by a name of its own: USB 2, CAN, RS-485, sound, the two inputs of an amplifier.

BY ITS DATASHEET, which goes before a name: the skill find-high-speed-nets reads there how far apart the lines of a link may arrive and records it on the
board (save_length_groups). A record is for any group of nets, not for pairs alone.
"""
import collections
import re

#: {link: (what stands in the name of a net or of a pin, the connectors made for it by the name of their footprint or their value)}, whole words, in capitals
LINKS = {
    'PCIe': (r'PCIE?(X\d*)?\d*|PEX\d*|PE[RT]X?[PN]?\d*|OCULINK', r'PCIE\w*|PCIEXPRESS|OCULINK'),
    # (the port's own D+ and D- are USB 2)
    'USB 3': (r'(USB)?SS\d* [RT]X\w*|(USB)?SS[RT]X\w*|SUPERSPEED [RT]X\w*|USB3\w* (\d+ )?[RT]X\w*', None),
    'SATA': (r'E?SATA\d*|SAS\d*', r'E?SATA|SFF8087'),
    'HDMI, DVI or DisplayPort': (r'HDMI\d*|TMDS\d*|DVI\d*|DDMIC?\d*|[GF]PDI\d*|DISPLAYPORT|EDP\d*', r'HDMI|DISPLAYPORT|DVI'),
    'MIPI': (r'MIPI\d*|M?CSI\d*|DSI\d*|[DC]PHY\d*|CAM\d* ([A-Z] )?(D\d*|CK\d*|CLK\d*)', None),
    'LVDS': (r'(SUB|MINI)?LVDS\d*|SLVS\d*|FPDLINK\w*|GMSL\d*', None),
    'Ethernet': (r'ETH(ERNET|\d*)|E?PHY\d*|S?GMII\d*|QSGMII\d*|XAUI\d*|XFI\d*|MDI[PN]?\d*|TRD[PN]?\d*|TXRX[PNM]?|BI D[A-D]', r'Q?SFP'),
    'serial video': (r'(3G|6G|12G)?SDI\d*', None),
    "a memory's strobe or clock": (r'L?P?DDR\d*\w?|[LU]?R?DQS[LU]?\d*|WCK\d*', None),
}
#: What a pair of any fast link may be called, whichever it is; but not where a slow one is named beside it
ANY = {'a clock': r'SYSREF\d*|\w*CLK\d*|CK\d*', 'a serial link': r'SERDES\d*|GT[XPHYZ]E?\d*|MGT\w*|JESD\d*|SRIO\d*|LTPI|[TR]X[DC]?[PN]?\d*'}
SLOW = r'USB\d*|UART\d*|CAN(FD)?\d*|RS(232|422|485)|MODBUS|DMX\d*|DALI|I2S\d*|AUDIO|SPDIF'
#: A pin that can be many things is named after what it could be, not after what it is: an FPGA's, one of a controller's port
MANY = re.compile(r'^IO|^GPIO|^P[A-K]\d|^P[BLRT]\d+[A-D]\b|/')


#: What a pin of a pair is called without its sign where no link above tells: a USB port's D+, what an Ethernet jack or one of several like channels sends and takes
PAIR_PIN = r'(USB ?)?[DHTRU]?D\d*|DATA\d*|[TR]XD?[A-D]\d*'


def words(name):
    """the words of NAME in capitals, a space between them; a dash inside one is no end of it (PCI-E, RS-485)"""
    name = re.sub(r'(?<=[a-z])(?=[A-Z])', '_', re.sub(r'\b(PCI|RS|FPD|USB|C|D|SFF)-(?=\w)', r'\1', name or ''))
    return ' '.join(w for w in re.split(r'[^A-Z0-9]+', name.upper()) if w)


def link_of(names, pins=(), connectors=()):
    """the fast link that a differential pair belongs to by the NAMES of its nets, the functions of the PINS they go to and the names of the
    CONNECTORS they end at; None for one that nothing calls fast"""
    told, at = [words(n) for n in names] + [words(n) for n in pins if not MANY.search(n or '')], [words(n) for n in connectors]
    has = lambda pattern, its: bool(pattern) and any(re.search(rf'(?<!\S)(?:{pattern})(?!\S)', w) for w in its)          # noqa: E731
    for link, (its, made_for_it) in LINKS.items():
        if has(its, told) or has(made_for_it, at):
            return link
    return None if has(SLOW, told) else next((link for link, its in ANY.items() if has(its, told)), None)


def is_pair_pin(pin, unsigned):
    """whether a PIN whose name has a polarity sign is one of two that a part has for a pair, by what that name says UNSIGNED: a line that sends or takes data, or a clock. No sign
    alone tells (an amplifier's inputs, a supply, the two ends of a charge pump's capacitor have one too), nor a pin that can be many things"""
    return not MANY.search(pin) and bool(re.fullmatch(PAIR_PIN, words(unsigned)) or link_of((), [unsigned]))


#: The links whose lanes are pairs that a clock pair beside them is read by. Counted on 643 boards of designers: they lay all lanes of 55 of 78 such links within 2 mm of
#: one another. They do not where the clock is a single line: 16 of 132 (SD cards, flash memories, Ethernet's MII, a camera's or a display's parallel bus)
CLOCKED = 'MIPI', 'LVDS', 'HDMI, DVI or DisplayPort'
#: Which lane a word of a net's name says it is, and that it is the clock's: (what stands before that)
LANE, CLOCK = re.compile(r'(.*?)(?:[TR]XD?|DA?T?A?|LANE|LN|CH|Y)?\d\d?'), re.compile(r'(.*?)(?:[TR]XC|CLOCK|CLK|CK|(?<![A-Z\d])C)\d?')


def clocked_links(pcb):
    """[(name, [net ids], [the two of the clock], {net: (pad, pad)})]: the links of the board PCB whose lanes a clock pair of their own is read by (CLOCKED), told by the names of
    their nets, which are alike but for the lane (CSI0_D0_P, CSI0_CLK_P). The lanes are those that go where the clock goes; a link that runs on through parts in series
    has a stretch on either side of them, each a link of its own here. {net: its way}: match_lengths.ends_of"""
    from diff_xnet import find_ac_coupled_xnets
    from match_lengths import FEW, ends_of
    from net_queries import find_differential_pairs
    pairs = {k: q for k, q in find_differential_pairs(pcb, ['*']).items() if q.is_complete}
    its = {(q.p_net_id, q.n_net_id): (link_of_nets(pcb, (q.p_net_id, q.n_net_id)), q.p_net_name, q.n_net_name) for q in pairs.values()}
    if not any(link in CLOCKED for link, *_names in its.values()):
        return []
    ends, lanes = {}, {}
    for chain in [*([(q.p_net_id, q.n_net_id) for q in x.members] for x in find_ac_coupled_xnets(pcb, pairs)[0]), *([two] for two in its)]:
        for n, way in (ends_of(pcb, chain) or {}).items():
            ends.setdefault(n, way)
    for two, (link, p, n) in its.items():
        parts = {q.component_ref for q in ends.get(two[0], ()) if len(pcb.footprints[q.component_ref].pads) > FEW} if link in CLOCKED else ()
        # (what the two names have in common, a number that stands alone drawn to the word before it: TMDS_DATA_2)
        said = re.sub(r'(?<=[A-Z]) (?=\d\d?( |$))', '', words(''.join(a for a, b in zip(p, n) if a == b))).split()
        for k in range(len(said) - 1, -1, -1) if parts else ():
            clock, lane = CLOCK.fullmatch(said[k]), LANE.fullmatch(said[k])
            if clock or lane:
                lanes.setdefault((link, *said[:k], (clock or lane)[1], '*', *said[k + 1:]), ([], []))[not clock].append((two, parts))
                break
    out = []
    for (link, *name), (clocks, others) in sorted(lanes.items()):
        others = [two for two, parts in others if len(clocks) == 1 and parts == clocks[0][1]]
        if others:
            nets = [n for two in (clocks[0][0], *others) for n in two]
            out.append((' '.join([*(w for w in name if w and w != '*'), f'({link})']), nets, list(clocks[0][0]), {n: ends[n] for n in nets}))
    return out


def link_of_nets(pcb, nets):
    """link_of the NETS {id} of one pair, or of one that runs on through parts in series, on the board PCB"""
    return link_of(*called(pcb, nets))


def called(pcb, nets):
    """(the names of the NETS {id} of a pair, the functions of the pins they go to, the names and values of the parts these are of)"""
    from kicad_parser import non_aperture_pads
    pads = [q for n in nets for q in pcb.pads_by_net.get(n, ())]
    parts = {r: pcb.footprints[r] for r in {q.component_ref for q in pads} if r in pcb.footprints}
    # (a part of two pads is no end of a link, and its pins have no function)
    ends = {r for r, fp in parts.items() if len(non_aperture_pads(fp)) > 2}
    named = lambda r: ((parts[r].footprint_name or '').split(':')[-1], getattr(parts[r], 'value', '') or '')             # noqa: E731
    return [pcb.nets[n].name for n in nets], [q.pinfunction for q in pads if q.component_ref in ends], [w for r in sorted(ends) for w in named(r)]


def usb_at_any_speed(names, pins=(), connectors=()):
    """whether a pair is a USB port's D+ and D- that nothing calls a full-speed one (USB_FS_DP, OTG_FS_DM: 12 Mb/s, which do without a partner): it may
    then run at 480. Told by link_of's words"""
    told = [words(n) for n in (*names, *pins, *connectors)]
    has = lambda pattern: any(re.search(rf'(?<!\S)(?:{pattern})(?!\S)', w) for w in told)                              # noqa: E731
    return has(r'USB\d*') and not has('FS|FULL ?SPEED')


def fast_pairs(pcb, board, pairs):
    """{(P, N): what it is} of the PAIRS [(name, name)] of the board PCB, read from the file BOARD, those that do their work only side by side: the strobe
    or the clock that the nets of a memory are read by, told from its whole bus (match_lengths.timed_pairs), one of a link that is on record, one that
    is fast by the names of its nets, by its pins or its connectors (link_of), and USB 2 where nothing says that it runs at full speed only"""
    from match_lengths import timed_pairs
    ids = {n.name: i for i, n in pcb.nets.items() if n.name}
    timed, record, out = timed_pairs(pcb, board, links=False), {n: name for name, nets, *_more in recorded_groups(pcb, board) for n in nets}, {}
    for p in map(tuple, pairs):
        its = [ids[n] for n in p if n in ids]
        what = "a memory's strobe or clock" if any(n in timed for n in its) else next((f'of the link {record[n]} on record' for n in its if n in record), None)
        what = what or link_of(*called(pcb, its)) or ('USB 2, which nothing calls a full-speed one' if usb_at_any_speed(*called(pcb, its)) else None)
        if what:
            out[p] = what
    return out


def save_length_groups(board_path, groups):
    """Record on the board how far apart the nets of its fast links may be, as their datasheets say: GROUPS {name: {'nets': [net, ...], 'tolerance_mm' or
    'tolerance_ps': .., 'within_pairs': True, 'by': [net, ...], 'why': '...'}}. Two nets are a pair whatever they are called; of more, 'within_pairs' holds the
    two lines of each pair among them to each other, and without it every net is held to the others, or to the strobe or clock named in 'by'. A pair that runs
    on through a capacitor or a resistor is named by its two nets on either side. Replaces what was recorded. ValueError, with all that is wrong, where a net is not on
    the board or a group does not say what it allows"""
    from kicad_parser import parse_kicad_pcb
    from net_queries import find_differential_pairs
    from protected_nets import persist_length_groups, pro_path_for_board
    pcb = parse_kicad_pcb(board_path)
    ids, wrong, known = {n.name: i for i, n in pcb.nets.items() if n.name}, [], {'nets', 'tolerance_mm', 'tolerance_ps', 'within_pairs', 'by', 'why'}
    for name, g in groups.items():
        nets, by = list(dict.fromkeys(g.get('nets') or ())), list(g.get('by') or ())
        wrong += [f'{name}: no net {n!r} on the board' for n in dict.fromkeys((*nets, *by)) if n not in ids]
        wrong += [f'{name}: {k!r} is no word of a group' for k in g if k not in known]
        given = [g[k] for k in ('tolerance_mm', 'tolerance_ps') if g.get(k) is not None]
        if len(given) != 1 or not isinstance(given[0], (int, float)) or not given[0] > 0:
            wrong.append(f"{name}: one of 'tolerance_mm' and 'tolerance_ps' has to be a number above 0")
        if len(nets) < 2:
            wrong.append(f'{name}: fewer than two nets')
        if by and not set(by) <= set(nets):
            wrong.append(f"{name}: the nets of 'by' belong among its 'nets'")
        if g.get('within_pairs') and by:
            wrong.append(f"{name}: 'within_pairs' and 'by' exclude each other")
        if len(nets) > 2 and g.get('within_pairs'):
            two = {n for q in find_differential_pairs(pcb, nets).values() if {q.p_net_name, q.n_net_name} <= set(nets) for n in (q.p_net_name, q.n_net_name)}
            wrong += [f'{name}: {n!r} has no partner in it by its name (record such a pair as a group of its two nets)' for n in nets if n in ids and n not in two]
        elif len(nets) > 2 and g.get('tolerance_ps'):
            on = collections.Counter(r for n in nets if n in ids for r in {p.component_ref for p in pcb.pads_by_net.get(ids[n], ())})
            part, most = max(on.items(), key=lambda t: t[1], default=(None, 0))
            if most < len(nets):
                wrong.append(f'{name}: a time is taken from one part, and only {most} of its {len(nets)} nets go to {part}: name the nets between one part and the next')
    if wrong:
        raise ValueError('; '.join(wrong))
    return persist_length_groups(pro_path_for_board(board_path), groups)


def recorded_groups(pcb, board):
    """[(name, [net ids], {'mm' or 'ps': tolerance}, [ids of the strobe or clock], whether it holds for the two lines of each pair)] recorded on the board PCB, read
    from the file BOARD, of those of whose nets at least two are still on it"""
    from protected_nets import read_length_groups_for_pcb_data
    ids, out = {n.name: i for i, n in pcb.nets.items() if n.name}, []
    for name, g in sorted(read_length_groups_for_pcb_data(pcb, board).items()):
        nets = [ids[n] for n in dict.fromkeys(g.get('nets') or ()) if n in ids]
        most = {u: float(g['tolerance_' + u]) for u in ('mm', 'ps') if g.get('tolerance_' + u)}
        if len(nets) > 1 and len(most) == 1:
            out.append((name, nets, most, [ids[n] for n in g.get('by') or () if n in ids], bool(g.get('within_pairs')) or len(nets) == 2))
    return out
