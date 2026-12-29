"""WHAT THE PARTS AND NETS OF A BOARD ARE, on record: its antennas and the lines to them, its crystals, the switch nodes, input loops and feedback nets of its
converters, its hot pads, the outputs of its power stages, the nets in front of its supplies, its sensitive inputs, its fast lines, its high voltages, its isolation
barriers and what stands on either side of them (KINDS).

WHERE IT IS KNOWN FROM. An agent finds it out, from the circuit and from the datasheets, and records it here (save_circuit): the skills plan-pcb-routing,
find-high-speed-nets and analyze-power-nets. A name, a reference or a footprint shows it where to look and proves nothing: an antenna can hang on a net called
Net-(C7-Pad1). A kind is recorded WHOLE: all there are on the board, each with why; or that there is none; or that it could not be told.

WHO READS IT. Every step, by one function for each kind (antennas and crystals in crystals_and_antennas; those of the other kinds stand with the steps they are for). Each asks the
record first (on_record). A kind on record is what the record says it is, and no name is asked. Only where nothing is recorded, as when autoroute.py runs by itself, or
where the record says "not known", does the function go by what the board file says: a net class, a pin's type, a reference, a library's name, the circuit. What
it returns says which of the two it was (Found.recorded, Found.by).

What is recorded elsewhere stays there: the roles of the parts in the power tree and the current of each net (power_paths.save_power_analysis), how equally long the
lines of a link have to be (fast_nets.save_length_groups), which parts are a card's edge (card_edges.save_card_edges).
"""

#: {kind: (what it is, the fields of a row it must have, of which at least one, those it may have besides)}. A row is a dictionary of these fields and `why`
KINDS = {
    'antenna': ('what sends or receives, and the line to it', (), ('part', 'area', 'nets'), ('chip', 'pins', 'series', 'ohms', 'mhz')),
    'crystal': ('a crystal, a resonator or an oscillator, and its lines', ('part', 'nets'), (), ('chip', 'pins', 'mhz')),
    'switch_node': ("the net between a converter's switch and its coil", ('net', 'chip', 'coil'), (), ('parts',)),
    'input_loop': ("a converter's supply pins and the capacitor that feeds them; of one that steps up, the pad that gives its pulses on and the capacitor there", ('chip', 'pins', 'cap'), (), ('ground_pins',)),
    'feedback': ('the net by which a converter senses its output', ('net', 'chip'), (), ('pins', 'senses')),
    'power_output': ("the output of a power stage: a motor's phase, a loudspeaker's line, a heater", ('nets',), (), ('chip', 'parts')),
    'hot_pad': ('a pad that leads heat out of its part', ('part', 'pad'), (), ('heat',)),
    'supply_line': ('a net a supply comes in by, in front of its fuse, switch or filter', ('nets',), (), ('parts',)),
    'sensing': ('the lines by which a chip reads a current over a resistor, or a voltage at a far place over net ties', ('chip', 'pins'), ('part', 'nets'), ('series', 'ohms')),
    'sensitive_input': ('a line whose few millivolts or nanoamperes count', ('nets',), (), ('chip', 'pins', 'parts')),
    'fast_line': ('a single line with steep edges', ('nets',), ('mhz', 'rise_ns'), ('chip',)),
    'barrier': ('a part that isolates: an optocoupler, a digital isolator, a transformer, a relay, a mains entry', ('part', 'sides'), (), ('mm',)),
    'domain': ('what stands on one side of the barriers, with the ground it is poured with', ('ground',), ('nets', 'parts'), ()),
    'high_voltage': ('a net whose voltage asks for more distance than the clearance', ('nets', 'volts'), (), ('mm',)),
    'pair': ('the two lines of a differential pair, `nets` in this order: the positive one, the other', ('nets',), (), ('chip', 'pins', 'ohms')),
}
#: What the fields hold. A part is named by its reference, a net by its name, a pad by its number on the row's `chip` (or `part`), one of any part as 'U3.7'.
#: `area`: the corners, in mm, of the ground the thing takes, where its part does not show it (one end of a module, a drawing without a part)
#: `sides`: the pads of the part on each side of a barrier, a list a side; `mm`: the distance to keep between them, or from a high voltage to every other net.
#: `ground`: a net, or 'none' where nothing is poured (mains, a relay's contacts); the `nets` or `parts` of a domain are as many as it takes to tell it.
#: `volts`: the highest the net has against the nets beside it
FIELDS = {
    'part': 'a part', 'chip': 'a part', 'coil': 'a part', 'cap': 'a part', 'parts': 'parts', 'series': 'parts', 'net': 'a net', 'nets': 'nets', 'pad': 'a pad', 'pins': 'pads',
    'ground_pins': 'pads', 'senses': 'pads of any part', 'area': 'points', 'sides': 'lists of pads', 'ground': 'a net or none', 'ohms': 'a number', 'mhz': 'a number', 'rise_ns': 'a number', 'mm': 'a number',
    'volts': 'a number', 'heat': 'words',
}
#: What a kind's record is where it has no rows: {this: why}
NONE, NOT_KNOWN = 'none', 'not known'


class Found(list):
    """The rows of one kind on one board, each with its `why`. `recorded`: they are what the board's record says, not what the board file says by itself. `by`: who said
    so. `none`: why the board has none of it, where the record says that (an empty list, and no name is asked)"""

    def __init__(self, rows=(), recorded=False, by='the board itself', none=''):
        super().__init__(rows)
        self.recorded, self.by, self.none = recorded, by, none

    def said(self, what, most=6):
        """who says what, in a line for a run's log, MOST rows of it by name: WHAT names a row"""
        if not self:
            return f'none on this board, says {self.by}: {self.none}' if self.recorded else 'none that the board tells'
        return '; '.join(f"{what(r)}: {r.get('why', '')}" for r in self[:most]) + (f'; {len(self) - most} more' if len(self) > most else '') + (
            f' (recorded by {self.by})' if self.recorded else ' (by the board alone: nothing is recorded)')


def _wrong(pcb, kind, row):
    """what is wrong with a ROW of KIND on the board PCB, a list of sentences"""
    _what, must, one_of, may = KINDS[kind]
    if not isinstance(row, dict):
        return ['a row is a dictionary']
    out = [f'{f} is no field of it' for f in row if f not in (*must, *one_of, *may, 'why')]
    out += [f'it needs {f}' for f in must if row.get(f) in (None, '', [], ())]
    if one_of and all(row.get(f) in (None, '', [], ()) for f in one_of):
        out.append('it needs one of ' + ', '.join(one_of))
    if not isinstance(row.get('why'), str) or not row['why'].strip():
        out.append('say why: what tells it, and where that is written')
    if kind == 'pair' and isinstance(row.get('nets'), (list, tuple)) and (len(row['nets']) != 2 or row['nets'][0] == row['nets'][1]):
        out.append('nets: a pair has two, the positive line first')
    if kind == 'sensing' and isinstance(row.get('pins'), (list, tuple)) and len(row['pins']) > 2:
        out.append('pins: the one or two that read; another reading is another row')
    nets = {n.name for n in pcb.nets.values() if n.name}
    at = pcb.footprints.get(row.get('chip') or row.get('part'))
    has = {str(p.pad_number) for p in at.pads} if at is not None else ()
    for field, v in row.items():
        holds = FIELDS.get(field)
        if holds is None or v is None:
            continue
        several = holds in ('parts', 'nets', 'pads', 'pads of any part', 'points', 'lists of pads')
        if several != isinstance(v, (list, tuple)):
            out.append(f'{field} is ' + ('a list' if several else 'one, no list'))
            continue
        if holds == 'lists of pads' and len(v) < 2:
            out.append(f'{field}: a barrier has two sides at least')
        for x in v if several else [v]:
            if holds in ('a part', 'parts'):
                bad = x not in pcb.footprints and f'no part {x!r} on the board'
            elif holds in ('a net', 'nets'):
                bad = x not in nets and f'no net {x!r} on the board'
            elif holds in ('a pad', 'pads'):
                bad = at is not None and str(x) not in has and f"no pad {x!r} on {row.get('chip') or row.get('part')}"
            elif holds == 'pads of any part':
                ref, _dot, number = str(x).rpartition('.')
                bad = (ref not in pcb.footprints or number not in {str(p.pad_number) for p in pcb.footprints[ref].pads}) and f'no pad {x!r} on the board'
            elif holds == 'a net or none':
                bad = x not in nets and x != NONE and f"no net {x!r} on the board (and nothing poured is 'none')"
            elif holds == 'lists of pads':
                gone = [n for n in x if str(n) not in has] if isinstance(x, (list, tuple)) and x else None
                bad = f'{field}: {x!r} is no list of pads' if gone is None else at is not None and gone and f"no pad {gone[0]!r} on {row.get('chip') or row.get('part')}"
            elif holds == 'points':
                bad = not (isinstance(x, (list, tuple)) and len(x) == 2 and all(isinstance(c, (int, float)) for c in x)) and f'{field}: {x!r} is no point (x, y) in mm'
            elif holds == 'a number':
                bad = (not isinstance(x, (int, float)) or isinstance(x, bool) or not x > 0) and f'{field}: {x!r} is no number above 0'
            else:
                bad = not isinstance(x, str) and f'{field}: {x!r} is no text'
            if bad:
                out.append(bad)
    return out


def save_circuit(board_path, kinds, by, live=None, pcb=None):
    """Record on the board what its parts and nets are. KINDS {kind: what of it there is}, a kind of KINDS whole: the list of its rows, {'none': why} where the board
    has none, {'not known': why} where it could not be told, or None to take back what is recorded of it. A kind that is not named stays as it is. BY: the skill that says so.

        save_circuit('board.kicad_pcb', {
            'antenna': [{'part': 'AE1', 'nets': ['Net-(U4-LNA_IN)', 'Net-(AE1-FEED)'], 'chip': 'U4', 'pins': ['1'], 'series': ['L1'], 'ohms': 50, 'mhz': 2440,
                         'why': "the radio's pin LNA_IN over the filter C7, L1, C8 to the chip antenna (data sheet, page 31)"}],
            'crystal': {'none': 'the module has its own'},
        }, by='find-high-speed-nets')

    Into the project of the file BOARD_PATH, or into LIVE, the board open in KiCad, whose PCBData PCB is. ValueError, with all that is wrong, where a kind, a field, a part, a
    net or a pad is unknown or nothing says why; nothing is recorded then. -> whether the record changed"""
    from protected_nets import persist_circuit, pro_path_for_board
    if pcb is None:
        from kicad_parser import parse_kicad_pcb
        pcb = parse_kicad_pcb(board_path)
    wrong, out = [], {}
    if not isinstance(by, str) or not by.strip():
        wrong.append('say who says so (by)')
    if not isinstance(kinds, dict):
        raise ValueError('what the parts are is a dictionary {kind: ..}')
    for kind, said in kinds.items():
        if kind not in KINDS:
            wrong.append(f"{kind}: no such kind; there are {', '.join(KINDS)}")
        elif said is None:
            out[kind] = None
        elif isinstance(said, dict):
            word = next((w for w in (NONE, NOT_KNOWN) if list(said) == [w]), None)
            if word is None or not isinstance(said[word], str) or not said[word].strip():
                wrong.append(f"{kind}: the list of what there is, {{'none': why}} or {{'not known': why}}")
            else:
                out[kind] = {word: said[word].strip(), 'by': by}
        elif not isinstance(said, (list, tuple)) or not said:
            wrong.append(f"{kind}: the list of what there is; where there is nothing, {{'none': why}}")
        else:
            bad = [f'{kind} {k + 1}: {w}' for k, row in enumerate(said) for w in _wrong(pcb, kind, row)]
            wrong += bad
            if not bad:
                as_text = {'a pad': str, 'pads': lambda v: [str(x) for x in v], 'lists of pads': lambda v: [[str(x) for x in side] for side in v]}
                out[kind] = {'rows': [{f: v.strip() if f == 'why' else as_text.get(FIELDS.get(f), lambda v: v)(v) for f, v in row.items() if v is not None} for row in said], 'by': by}
    if wrong:
        raise ValueError('; '.join(wrong))
    return persist_circuit(pro_path_for_board(board_path) if board_path else '', out, board=live)


def on_record(pcb_data, kind, input_file=None):
    """What the board's record says of KIND: Found, its rows, an empty one where the board has none of it. None where nothing is recorded or the record says "not known":
    the reader then goes by the board itself. A row that names a part, a net or a pad the board no longer has is left out; where that leaves none of them, None"""
    from protected_nets import read_circuit_for_pcb_data
    if kind not in KINDS:
        raise ValueError(f"{kind}: no such kind; there are {', '.join(KINDS)}")
    said = read_circuit_for_pcb_data(pcb_data, input_file).get(kind) or {}
    rows = [r for r in said.get('rows') or () if not _wrong(pcb_data, kind, r)]
    return Found(rows, recorded=True, by=said.get('by') or 'the record', none=said.get(NONE, '')) if rows or NONE in said else None


def not_known(pcb_data, input_file=None):
    """{kind: why} of the kinds that an agent looked for and could not tell"""
    from protected_nets import read_circuit_for_pcb_data
    return {k: v[NOT_KNOWN] for k, v in read_circuit_for_pcb_data(pcb_data, input_file).items() if NOT_KNOWN in v}


def split_result(value):
    """(the RESULT line of a skill's run without it, {kind: what of it there is}, what is wrong with that or '') of a line that ends in CIRCUIT= and a JSON: a run that may
    write nothing says there what the parts are, `RESULT=2.5 CIRCUIT={"antenna": {"none": "no radio on the board"}}` (the plugin's buttons)"""
    import json
    rest, _mark, text = (value or '').partition('CIRCUIT=')
    if not text.strip():
        return rest.rstrip(' ;'), {}, ''
    try:
        kinds = json.loads(text)
    except ValueError as e:
        return rest.rstrip(' ;'), {}, f'no JSON: {e}'
    return (rest.rstrip(' ;'), kinds, '') if isinstance(kinds, dict) else (rest.rstrip(' ;'), {}, 'no JSON object {kind: ..}')
