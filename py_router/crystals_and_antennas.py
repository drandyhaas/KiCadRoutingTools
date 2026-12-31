"""THE CRYSTALS OF A BOARD, ITS ANTENNAS, AND THE LINES THAT BELONG TO THEM: what the board's record says (circuit_record: an agent found it out), else what the board file
says by itself.

A CRYSTAL OR AN OSCILLATOR is told by a word and by its circuit together. The word: crystal, resonator, oscillator, TCXO .. in the name of its footprint, of its library
or in its value; or a reference that begins with Y; or a frequency for a value. The circuit: two signal lines and else nothing but ground (a crystal), or ground, a supply and one to
three signal lines (an oscillator). Over 618 boards 456 parts pass both, and of 268 boards whose nets speak of a crystal two are missed. The word alone takes a bead of
"600R@100MHz", the circuit alone a filter.

AN X IS A TERMINAL, A PLUG OR A SOCKET by the standards of references, and a crystal by habit: one only where such a word says so, or the names of its pins or of its lines
(called_a_clock). Of 50 parts called X on 650 boards whose package is no crystal's by its name 33 are connectors. Of the 17 others a word or a frequency gives 14 away, their pins two
(V+, GND, OUT and EN) and its lines one (XTA and XTB). The 26 such parts called Y are all crystals or oscillators.

ITS LINES are the nets from its pads to the chip, and those behind a part in series with one (the resistor in front of XOUT).

A RADIO LINE begins or ends at an antenna (a reference AE or ANT, the word in its name), at a coaxial connector (U.FL, SMA, MMCX, BNC ..) or at a chip's pin that is called one
(ANT, RFIN, LNA_IN), or its net class says so. It goes on through every part in series, a matching coil, a capacitor, a filter, to its other end. The word alone does not say how
fast a coaxial line is: the same socket takes a photodiode's voltage or a trigger. IT IS AS WIDE AS ITS OHMS ASK (feed_widths, ask_feed_widths), as its designers draw it, and laid before
the pins of its chip are led out, as a crystal's lines are (lines_first).

AN ANTENNA HAS A GROUND OF ITS OWN (antenna_areas): nothing of another net under it, or between it and the board's edge.

NOTHING FOREIGN GOES THROUGH A PART THAT RESONATES, FILTERS OR HOLDS A FIELD: a crystal, an oscillator, a coil, a filter, a balun or a transformer (quiet_areas). A track
between its pads takes up the clock or the field, and gives its own edges to them. The ground there is its own nets' and the ground's. On 578 boards the designers have a track
between the pads of 2 % of 335 crystals and oscillators and of 4 % of 965 coils; the router had one in 24 and in 20 %. A part on more than two legs is left out: the can of an
oscillator as wide as a chip, where 8 of 13 designers lead a bus through. Through a resistor or a capacitor a track may go: often it has no other way; but not where a radio line goes
through the part.
"""
import copy
import os
import re

import _placer_path  # noqa: F401  (placement lives in py_placer/)
from circuit_record import Found, on_record
from small_supplies import ohms

#: What a crystal, a resonator or an oscillator is called
CLOCK = re.compile(r'crystal|xtal|quartz|quarz|reson[ae]tor|osc?cil+ator|(?<![a-z])(?:t|v|vc|o)?cxo(?![a-z])|(?<![a-z])osc(?![a-z])', re.I)
#: A value that is a frequency and no more of one than that ("600R@100MHz" is a bead's)
HERTZ = re.compile(r'(?<![\d.,@])\d+(?:[.,]\d+)?\s*[km]hz(?![a-z])|(?<!\d)32[.,]?768', re.I)
#: ... as short as it is written beside the reference of a crystal: 12M
SHORT_HERTZ = re.compile(r'\s*\d+(?:[.,]\d+)?\s*[km]\s*', re.I)
#: The references that are a crystal's by themselves, and those that may be one's
Y_REF, MAY_REF = re.compile(r'(?:Y|XTAL|XT|XO|TCXO|OSC)_?\d', re.I), re.compile(r'(?:X|Q|G|CR|U|IC)_?\d', re.I)
#: An oscillator's supply pin, where the net does not tell
_SUPPLY_PIN = re.compile(r'V(?:CC|DD|IN|S)?(?:_\d+)?$|V\+|SUPPLY', re.I)
#: ... and one that switches it on or tunes it: no line of the clock
_CONTROL_PIN = re.compile(r'EN|OE|E/?D|INH|ST(?:BY|ANDBY)?(?:_|$)|~|TRI|V?C(?:ON|TRL|TUNE)|NC|N\.C', re.I)
#: ... the one its clock comes out at
_CLOCK_PIN = re.compile(r'(?:F_?)?OUT(?:PUT)?[_+\-PN]*\d?|CLK\w*', re.I)
#: A crystal's line by its name, the net's or that of the chip's pin, which KiCad calls a net after: XTAL1, XTA, XI, XOUT32, OSC_IN, OSC32_OUT, HSE
_CLOCK_LINE = re.compile(r'(?<![a-z0-9])(?:xtal[a-z0-9]*|xt[abio]\d?|x(?:i|o|in|out)\d*|x[cl][12]|osc(?:i|o|in|out)?\d*|[hl]se)(?![a-z0-9])', re.I)


def copper_pads(fp):
    """the pads of FP that carry copper: no paste window, no bare hole"""
    from kicad_parser import non_aperture_pads
    return [p for p in non_aperture_pads(fp) if p.pad_type != 'np_thru_hole' and any(str(l).endswith('.Cu') for l in p.layers)]


def _plain_ref(ref):
    """a reference without what a second block of its name or a glued qualifier adds (`Y1~2`, `rY1`)"""
    return re.sub(r'^[a-z]+(?=[A-Z])', '', ref.split('~')[0])


def called_a_clock(ref, fp):
    """what calls the part a crystal or an oscillator, in words, or ''"""
    ref, value = _plain_ref(ref), (fp.value or '').strip()
    if CLOCK.search(fp.footprint_name or ''):
        return f'its footprint is called {fp.footprint_name}'
    if CLOCK.search(value):
        return f'its value is {value}'
    if Y_REF.match(ref):
        return f'its reference is {ref}'
    if MAY_REF.match(ref) and '@' not in value and (HERTZ.search(value) or ref[0] in 'XxQq' and SHORT_HERTZ.fullmatch(value)):
        return f'its value {value} is a frequency'
    return _a_clock_by_its_pads(fp) if re.match(r'X_?\d', ref, re.I) else ''


def _a_clock_by_its_pads(fp):
    """what the names at the pads of FP, a part called X, say of it: an oscillator's pins and no other, or the two lines of a crystal. In words, or ''"""
    from net_queries import is_ground_net_name
    from placement.roles import _copper_pads, pin_function_name

    def ground(name):
        return is_ground_net_name(name) or name.split('/')[-1].upper().startswith('VSS')
    pads = _copper_pads(fp)
    pins = {re.sub(r'[~{}]', '', pin_function_name(p)) for p in pads} - {''}
    left = {n for n in pins if not ground(n) and not _CONTROL_PIN.match(n)}
    feeds = {n for n in left if _SUPPLY_PIN.match(n)}
    if feeds and left - feeds and all(_CLOCK_PIN.fullmatch(n) for n in left - feeds):
        return f"its pins are an oscillator's, {', '.join(sorted(pins))}"
    lines = {n for p in pads for n in (getattr(p, 'net_name', ''),) if n and not ground(n) and not n.startswith('unconnected-')}
    if len(lines) == 2 and all(_CLOCK_LINE.search(n) for n in lines):
        return f"its lines are a crystal's, {' and '.join(sorted(lines))}"
    return ''


def roles_of(pcb):
    """({ids of the grounds}, {ids of the supplies})"""
    from list_nets import net_roles
    said = net_roles(pcb)
    of = lambda role: {i for i, n in pcb.nets.items() if said.get(n.name, ('',))[0] == role}           # noqa: E731
    return of('ground'), of('supply')


def in_series(pcb, net, ref, ground, supply):
    """[(the part, its other net)] of the parts of two pads that lead on from NET, but for REF: none to a ground or a supply"""
    out = []
    for p in pcb.pads_by_net.get(net, ()):
        fp = pcb.footprints.get(p.component_ref)
        if fp is None or p.component_ref == ref or getattr(fp, 'dnp', False):
            continue
        nets = [q.net_id for q in copper_pads(fp) if q.net_id]
        far = set(nets) - {net}
        if len(nets) == 2 and len(far) == 1 and not far & (ground | supply):
            out.append((p.component_ref, far.pop()))
    return sorted(set(out))


def crystals(pcb):
    """The board's crystals, resonators and oscillators: Found, rows {'part', 'nets': its lines by name, 'chip', 'why'}, as recorded, or as the board itself tells them (the
    module's text)"""
    said = on_record(pcb, 'crystal')
    if said is not None:
        return said
    named = [(ref, fp, called_a_clock(ref, fp)) for ref, fp in sorted(pcb.footprints.items())]
    named = [(ref, fp, why) for ref, fp, why in named if why and 2 <= len(copper_pads(fp)) <= 10]
    if not named:
        return Found()
    ground, supply = roles_of(pcb)
    rows, big = [], {r for r, fp in pcb.footprints.items() if len(copper_pads(fp)) > 2}
    for ref, fp, why in named:
        pads = [p for p in copper_pads(fp) if p.net_id]
        live = {p.net_id for p in pads if p.net_id not in ground and any(q.component_ref != ref for q in pcb.pads_by_net.get(p.net_id, ()))}
        feeds = {p.net_id for p in pads if p.net_id in live and (p.net_id in supply or 'power_in' in (p.pintype or '') or _SUPPLY_PIN.match(p.pinfunction or ''))}
        lines = live - feeds
        if feeds:
            steers = {p.net_id for p in pads if p.net_id in lines and _CONTROL_PIN.match(p.pinfunction or '')}
            lines = lines - steers or lines
            if not 1 <= len(lines) <= 3:
                continue
        elif len(lines) != 2:
            continue
        nets, chips = sorted(lines), {}
        for n in sorted(lines):
            at = {p.component_ref for p in pcb.pads_by_net[n]} & big - {ref}
            for part, far in in_series(pcb, n, ref, ground, supply) if not at else ():
                there = {p.component_ref for p in pcb.pads_by_net[far]} & big - {ref, part}
                if there and far not in nets:
                    nets.append(far)
                    at |= there
            for r in at:
                chips[r] = chips.get(r, 0) + 1
        chip = min(chips, key=lambda r: (-chips[r], -len(pcb.footprints[r].pads), r), default=None)
        rows.append({'part': ref, 'nets': [pcb.nets[n].name for n in nets], 'why': f"{why}, and {'an oscillator' if feeds else 'a crystal'}'s circuit stands round it",
                     **({'chip': chip} if chip else {})})
    return Found(rows)


def swinging(pcb):
    """The rows of `crystals` that swing on their chip: no oscillator, a part with a supply of its own. That one drives its line, often all over the board, and nothing beside it
    disturbs it"""
    rows = crystals(pcb)
    supply = roles_of(pcb)[1] if rows else ()
    return [r for r in rows if not any(p.net_id in supply for p in pcb.footprints[r['part']].pads)]


#: An antenna: by its reference, or by the word in the name of its footprint, of its library or in its value
ANT_REF, ANTENNA = re.compile(r'(?:AE|ANT)[-_A-Z]*\d', re.I), re.compile(r'antenna|(?<![a-z])ant(?![a-z])', re.I)
#: A coaxial connector. SMA is a diode's package too: that word counts on a connector's reference alone
COAX = re.compile(r'(?<![a-z0-9])(?:rp-?)?(?:bnc|fakra|mmcx|mcx|u[._-]?fl|w[._]?fl|i-?pex|mhf\d*[a-z]?|sm[bp])(?![a-z])|coax', re.I)
SMA, PLUG_REF = re.compile(r'(?<![a-z0-9])(?:rp-?)?sma(?![a-z])', re.I), re.compile(r'(?:J|X|P|CN|CONN?|RF|K|SMA|BNC|TP)[-_A-Z]*\d', re.I)
#: A chip's pin a radio line begins at: ANT, LoRa_Ant, RF, RF1, RFIO, RFIN+, RF_OUT_A-, RFO_HP, LNA_IN. No pin that switches or feeds one
RF_PIN = re.compile(r'(?:[A-Z0-9.]+_)?(?:ANT(?:ENNA)?(?:_(?:MAIN|DRX|GNSS|LTE|WIFI|BT|FM))?|RF(?:_?(?:IN|OUT|IO|COM|I|O|C|IP|ANT))?|RFIO|LNA_?(?:IN|OUT)|PA_?(?:OUT|BOOST))(?:_?(?:[ABPN]|[HL][PFI]|LO|\d{1,2}|[+-]))*', re.I)
NO_RF_PIN = re.compile(r'P[A-Z]\d', re.I)
#: A net class of radio lines, by its name
RF_CLASS = re.compile(r'(?<![a-z])(?:rf|ant(?:enna)?|radio|gnss|gps)(?![a-z])', re.I)
#: A resistor of so many ohms at most stands in series with a radio line (an attenuator's, a source's 50); a larger one feeds or senses it
RF_OHMS = 100.0


def an_antenna(ref, fp):
    """what calls the part an antenna, in words, or ''. A chip or a module of more than 8 pads is none, whatever its description tells of an antenna"""
    ref, name, value = _plain_ref(ref), (fp.footprint_name or '').replace('_', ' '), (fp.value or '').replace('_', ' ')
    if ANT_REF.match(ref):
        return f'its reference is {ref}'
    if len(copper_pads(fp)) > 8 or re.match(r'(?:JP|SJ|R|C|U|IC|Q|D)\d', ref):
        return ''
    return next((f'its {what} is called {t}' for what, t in (('footprint', name), ('value', value)) if ANTENNA.search(t)), '')


def a_coax_socket(ref, fp):
    """what calls the part a coaxial connector, in words, or ''"""
    ref, name, value = _plain_ref(ref), (fp.footprint_name or '').replace('_', ' '), (fp.value or '').replace('_', ' ')
    if re.match(r'(?:R|C|L|D|Q|U|IC|FB|FL|MP|H|JP)\d', ref) or re.search(r'mounting|hole|testpoint', name, re.I):
        return ''
    return next((f'its {what} is called {t}' for what, t in (('footprint', name.split(':', 1)[-1]), ('value', value), ('library', name.split(':', 1)[0] if ':' in name else ''))
                 if COAX.search(t) or SMA.search(t) and PLUG_REF.match(ref)), '')


def an_rf_pin(pad):
    """whether the chip calls the pin the end of a radio line"""
    fn = re.sub(r'[~{}]', '', (pad.pinfunction or '').strip())
    fn = fn[:-len(str(pad.pad_number)) - 1] if pad.pad_number and fn.endswith('_' + str(pad.pad_number)) and len(fn) > len(str(pad.pad_number)) + 1 else fn
    return any(RF_PIN.fullmatch(t) and not NO_RF_PIN.match(t) for t in fn.split('/'))


def _line_parts(pcb, ground, supply):
    """{net id: [(the part, the net behind it)]} of the parts a radio line goes through: capacitors, coils, small resistors, and filters of up to 8 pads"""
    from placement.roles import infer_role
    out = {}
    for ref, fp in pcb.footprints.items():
        role = infer_role(fp, ref, None)['role']
        filters = re.match(r'(?:FL|FLT|BPF|LPF|HPF|SAW)_?\d', _plain_ref(ref)) or re.search(r'(?<![a-z])saw(?![a-z])|filter|balun', fp.footprint_name or '', re.I)
        if role not in ('capacitor', 'inductor', 'resistor') and not filters or getattr(fp, 'dnp', False):
            continue
        pads = [p for p in copper_pads(fp) if p.net_id]
        nets = {p.net_id for p in pads} - ground - supply
        if len(pads) > 8 or not 2 <= len(nets) <= 4 or len(pads) == 2 and len(nets) != 2 or len(pads) > 2 and not filters:
            continue
        if role == 'resistor' and not (ohms(fp.value) or 0.0) <= RF_OHMS:
            continue
        for n in nets:
            out.setdefault(n, []).extend((ref, m) for m in sorted(nets) if m != n)
    return out


def rf_classes(pcb):
    """{net id: its class} of the nets whose net class is called one of radio lines"""
    from list_nets import net_class_memberships, read_design_rules
    path = getattr(pcb, 'source_path', '') or ''
    rules = read_design_rules(path) if path else {}
    named = {c for c in rules.get('classes') or {} if RF_CLASS.search(c)}
    if not named:
        return {}
    return {i: min(c & named) for i, c in net_class_memberships(path, {i: n.name for i, n in pcb.nets.items() if n.name}, rules).items() if c & named}


def radio_lines(pcb):
    """The radio lines by what the board itself says, whatever its record does: [{'nets': [ids, from the chip to the antenna], 'series': [the parts it goes through], 'ends': [(part, 'antenna' |
    'coax', what calls it so)], 'pins': [(chip, pad number)], 'class': its net class or ''}]"""
    ends, pins = {}, {}
    for ref, fp in sorted(pcb.footprints.items()):
        pads = [p for p in copper_pads(fp) if p.net_id]
        why = an_antenna(ref, fp)
        kind = 'antenna' if why else 'coax'
        why = why or a_coax_socket(ref, fp)
        for p in pads:
            if why:
                ends.setdefault(p.net_id, []).append((ref, kind, why))
            elif len(pads) > 2 and an_rf_pin(p):
                pins.setdefault(p.net_id, []).append((ref, str(p.pad_number)))
    classes = rf_classes(pcb)
    if not ends and not pins and not classes:
        return []
    ground, supply = roles_of(pcb)
    # (a coaxial socket has one line and its shield: a strip of many micro coaxes carries a camera's or a display's pairs)
    strips = {ref for its in ends.values() for ref, kind, _why in its if kind == 'coax' and len({p.net_id for p in copper_pads(pcb.footprints[ref]) if p.net_id} - ground) > 1}
    ends = {n: left for n, its in ends.items() for left in ([e for e in its if e[0] not in strips],) if left}
    begun = [n for n in dict.fromkeys([*sorted(pins), *sorted(ends), *sorted(classes)]) if n not in ground | supply and len(pcb.pads_by_net.get(n, ())) > 1]
    ways, seen, out = _line_parts(pcb, ground, supply) if begun else {}, set(), []
    for n in begun:
        if n in seen:
            continue
        nets, series, todo = [], [], [n]
        seen.add(n)
        while todo:
            at = todo.pop(0)
            nets.append(at)
            for ref, far in ways.get(at, ()):
                if far not in seen:
                    seen.add(far)
                    todo.append(far)
                    series.append(ref)
        out.append({'nets': nets, 'series': list(dict.fromkeys(series)), 'ends': list(dict.fromkeys(e for m in nets for e in ends.get(m, ()))),
                    'pins': list(dict.fromkeys(q for m in nets for q in pins.get(m, ()))), 'class': next((classes[m] for m in nets if m in classes), '')})
    return out


def antennas(pcb):
    """The board's antennas and radio lines: Found, rows {'part': the antenna or the socket, 'nets': the line by name, from the chip, 'series', 'chip', 'pins', 'why'}, as
    recorded, or as the board itself tells them (the module's text)"""
    said = on_record(pcb, 'antenna')
    if said is not None:
        return said
    rows = []
    for x in radio_lines(pcb):
        why = [w for _r, _k, w in x['ends'][:1]] + [f'the pin {q} of {r} is called the end of a radio line' for r, q in x['pins'][:1]] + (
            [f"its net class is {x['class']}"] if x['class'] else [])
        row = {'nets': [pcb.nets[n].name for n in x['nets']], 'why': ', '.join(why)}
        row.update({k: v for k, v in (('part', x['ends'][0][0] if x['ends'] else None), ('series', x['series']), ('chip', x['pins'][0][0] if x['pins'] else None),
                                      ('pins', [q for r, q in x['pins'] if r == x['pins'][0][0]] if x['pins'] else None)) if v})
        rows.append(row)
    return Found(rows)


def told(pcb):
    """[what the board's crystals, antennas and card edges are and who says so, a line a kind], for a run's log: autoroute.py, by itself, goes by the board's own words where nothing is
    recorded, and says so"""
    from card_edges import known, recorded
    cards = known(pcb)
    return [f'{what}: ' + found.said(lambda r: r.get('part') or (r.get('nets') or ['an area'])[0])
            for what, found in (('crystals', crystals(pcb)), ('antennas and radio lines', antennas(pcb))) if found or found.recorded] + (
        ['card edges: ' + '; '.join(f"{ref}: {x['why']}" for ref, x in sorted(cards.items()))
         + (' (on record)' if recorded(pcb) else ' (by the board alone: nothing is recorded)')] if cards else [])


#: (ohms) What a radio line is made for, where the board's record says nothing else: the sockets, the cables, the chips' and the antennas' own
RADIO_OHMS = 50.0
#: (mm) How far the ground poured beside a radio line keeps from it (pour_last.beside_impedance): its width is made for this gap (feed_widths)
FEED_GAP = 0.2
#: How far off its ohms a line may be: what a fab promises of a controlled impedance, 10 % (narrow_feeds)
OHMS_OFF = 0.1


def antenna_lines(pcb):
    """{net's name: ohms} of every line to an antenna, a coaxial connector or a chip's radio pin (antennas)"""
    return {n: float(row.get('ohms') or RADIO_OHMS) for row in antennas(pcb) for n in row.get('nets') or ()}


def feed_widths(pcb, nets, times=1.0):
    """{net id: mm}: how wide each of NETS (ids) that is such a line has to be, TIMES the ohms it is made for. By its net class, where that asks for more than the Default class does; else for its ohms, by the board's
    stackup, on the outer layer its pads stand on, over the next plane and with the ground poured beside it (FEED_GAP). None where neither the class nor the stackup tells: a board of two
    layers has a stackup all the same.

    The width is the designers' own. On 91 boards with such a line they drew it 1.05 times as wide in the middle of all, on two layers, on four and on six; the router at its
    signals' 0.1 mm, a third of that"""
    from impedance import calculate_width_for_impedance, nominal_stackup
    from list_nets import net_track_width_map_by_id, read_design_rules
    from net_queries import find_differential_pairs
    asked, layers = antenna_lines(pcb), list(pcb.board_info.copper_layers or ())
    # (the two lines of a pair have a width of their own, by the pair's ohms and gap)
    halves = {n for q in find_differential_pairs(pcb, ['*']).values() for n in (q.p_net_name, q.n_net_name)} if asked else ()
    mine = {i: asked[pcb.nets[i].name] for i in nets if i in pcb.nets and pcb.nets[i].name in asked and pcb.nets[i].name not in halves}
    if not mine or len(layers) < 2:
        return {}
    path = getattr(pcb, 'source_path', '') or ''
    rules = read_design_rules(path) if path else {}
    ordinary = ((rules.get('classes') or {}).get('Default') or {}).get('track_width') or 0.0
    out = {i: w for i, w in net_track_width_map_by_id(path, {i: pcb.nets[i].name for i in mine}, rules).items() if w > ordinary + 1e-6}
    at = pcb
    if not pcb.board_info.stackup:
        if len(layers) > 2:
            return out
        at = copy.copy(pcb)
        at.board_info = copy.copy(pcb.board_info)
        at.board_info.stackup = nominal_stackup(2, pcb.board_info.board_thickness or 1.6)
    known = {}
    for i, z in mine.items():
        if i in out:
            continue
        on = [l for p in pcb.pads_by_net.get(i, ()) for l in (layers[0], layers[-1]) if l in p.layers or '*.Cu' in p.layers]
        key = max((layers[0], layers[-1]), key=on.count), z
        if key not in known:
            known[key] = calculate_width_for_impedance(at, key[0], z * times, coplanar_gap=FEED_GAP).get('calculated_width_mm') or 0.0
        if known[key] > 0:
            out[i] = round(known[key], 3)
    return out


def ask_feed_widths(pcb, config, nets):
    """The run's NETS (ids) that are such lines are asked for at their width (feed_widths; config.net_track_widths), as a net of a wide class is: drawn as wide as there is room and narrower
    where there is none, so that none stays open for it. A net whose width is asked for already keeps that one: of a supply, by --power-nets, or for a declared impedance. -> {net id: mm}"""
    has = {*(config.power_net_widths or ()), *(config.net_layer_widths or ())}
    own = {i: w for i, w in feed_widths(pcb, [i for i in nets if i not in has]).items() if w > max(config.track_width, (config.net_track_widths or {}).get(i, 0.0)) + 1e-9}
    if own:
        config.net_track_widths, config.feed_nets = {**(config.net_track_widths or {}), **own}, config.feed_nets | set(own)
        by = {}
        for i, w in own.items():
            by.setdefault(w, []).append(pcb.nets[i].name)
        said = antennas(pcb)
        print(f"Lines to an antenna, a coaxial connector or a radio pin, as wide as their ohms ask where there is room ({'as recorded' if said.recorded else 'told by the board alone'}): "
              + '; '.join(f'{w:g} mm: ' + ', '.join(sorted(n)[:6]) + (f' and {len(n) - 6} more' if len(n) > 6 else '') for w, n in sorted(by.items())))
    return own


def narrow_feeds(pcb):
    """{net's name: {'asked_mm', 'under_mm', 'length_mm', 'narrowest_mm'}}: such lines in tracks so much narrower than they have to be (feed_widths) that they are OHMS_OFF off or more,
    the mm outside their own pads. A neck in one is a fault: it is laid only where there is no room, and said"""
    import shapely
    from net_keepouts import _pad_copper_rings
    out, wide = {}, feed_widths(pcb, list(pcb.nets))
    least = feed_widths(pcb, list(wide), 1 + OHMS_OFF) if wide else {}
    for i, want in wide.items():
        pads = shapely.union_all([shapely.Polygon(r).buffer(0) for p in pcb.pads_by_net.get(i, ()) for r in _pad_copper_rings(p) if len(r) > 2])
        its = [(s.width, shapely.LineString([(s.start_x, s.start_y), (s.end_x, s.end_y)]).difference(pads).length) for s in pcb.segments if s.net_id == i and not s.graphic
               and (s.start_x, s.start_y) != (s.end_x, s.end_y)]
        thin = [(w, mm) for w, mm in its if w < min(want, least.get(i, want)) - 1e-3 and mm > 1e-3]
        if thin:
            out[pcb.nets[i].name] = dict(asked_mm=want, under_mm=round(sum(mm for _w, mm in thin), 2), length_mm=round(sum(mm for _w, mm in its), 2), narrowest_mm=round(min(w for w, _mm in thin), 3))
    return dict(sorted(out.items(), key=lambda t: -t[1]['under_mm']))


#: What says that a part is a radio module: a word of its footprint's name, value, description or tags, or the name of one of the families in wide use (module_ends)
RADIO = re.compile(r'antenna|wi-?fi|bluetooth|\bble\b|zigbee|\blora(?:wan)?\b|\bpcb ant\b|\besp-?(?:32|8266|wroom|wrover|\d\d(?!\d))|\bmdbt\d|\bnrf24|\bnice nano\b', re.I)
#: (mm) How far beside an antenna, and before it on the board's side, no pour stands (antenna_areas). Of 21 antennas on their designers' boards half have ground nearer than 0.6 mm
#: before them; beside them it begins within 1 mm at three, at 1 to 2 mm at three, and at nine there is none for 5 mm; between them and the board's edge there is none
ANTENNA_BESIDE, ANTENNA_BEFORE = 2.0, 0.5
#: (mm) The least side of a patch antenna, which is fed from below and stands on the ground it needs
PATCH_MM = 10.0


def module_ends(pcb, text=None):
    """[(ref, the free end of its body as a shape, mm deep)] of the radio modules: a part whose own words say radio (RADIO), of eight pads and more, whose body reaches 3 mm and more past
    them on one side. That end holds the antenna. TEXT: the board's file (PCB's own, where none is given)"""
    from kicad_parser import _footprint_blocks_by_key, find_matching_paren, local_to_global, release_text_caches
    from shapely.geometry import Polygon
    if text is None:
        path = getattr(pcb, 'source_path', '') or ''
        if not os.path.isfile(path):
            return []
        with open(path, encoding='utf-8', errors='replace') as fh:
            text = fh.read()
    out = []
    for start, end, ref in _footprint_blocks_by_key(text):
        fp, block = pcb.footprints.get(ref), text[start:end]
        pads = [p for p in fp.pads if p.pad_type != 'np_thru_hole'] if fp else []
        words = re.findall(r'\((?:descr|tags|property "(?:Description|ki_description|ki_keywords)") "([^"]*)"', block)
        if len(pads) < 8 or not RADIO.search(' '.join([fp.footprint_name, fp.value or '', *words]).replace('_', ' ')) or a_coax_socket(ref, fp):
            continue
        drawn = [(float(x), float(y)) for m in re.finditer(r'\(fp_(?:line|rect|poly)\b', block)
                 for g in (block[m.start():find_matching_paren(block, m.start())],) if re.search(r'\(layer "[FB]\.(?:Fab|CrtYd|SilkS)"', g)
                 for x, y in re.findall(r'\((?:start|end|xy) ([-\d.]+) ([-\d.]+)\)', g)]
        if not drawn:
            continue
        (x0, x1), (y0, y1) = ((min(v), max(v)) for v in zip(*drawn))
        px, py = ([getattr(p, k) for p in pads] for k in ('local_x', 'local_y'))
        sides = ((x0, y0, min(px) - 0.8, y1), (max(px) + 0.8, y0, x1, y1), (x0, y0, x1, min(py) - 0.8), (x0, max(py) + 0.8, x1, y1))
        a, b, c, d = max(sides, key=lambda s: min(s[2] - s[0], s[3] - s[1]))
        deep = min(c - a, d - b)
        if deep >= 3.0:
            out.append((ref, Polygon([local_to_global(fp.x, fp.y, fp.rotation or 0.0, x, y) for x, y in ((a, b), (c, b), (c, d), (a, d))]), deep))
    release_text_caches()                       # (they held the board's text for the rest of the run)
    return out


def _bodies(pcb):
    """{ref: its body as drawn} (placement.body.board_bodies), read from the board's file once: a body stands in its part's own frame"""
    if getattr(pcb, '_drawn_bodies', None) is None:
        from placement.body import board_bodies
        pcb._drawn_bodies = board_bodies(pcb)
    return pcb._drawn_bodies


def _covers(pcb, ref, bodies):
    """what the part takes on the board, as a shape: the hull of its pads, of its drawn body and of the copper it draws"""
    import shapely
    from kicad_parser import local_to_global
    from net_keepouts import _pad_copper_rings
    fp, b = pcb.footprints[ref], bodies.get(ref)
    its = [shapely.Polygon(r).buffer(0) for p in copper_pads(fp) for r in _pad_copper_rings(p) if len(r) > 2]
    if b is not None and b.drawn_local is not None:
        x0, y0, x1, y1 = b.drawn_local
        its.append(shapely.Polygon([local_to_global(fp.x, fp.y, fp.rotation or 0.0, x, y) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]))
    its += [shapely.LineString([(s.start_x, s.start_y), (s.end_x + 1e-6, s.end_y)]).buffer(max(s.width, 0.02) / 2) for s in pcb.segments if s.graphic and s.owner_ref == ref]
    return shapely.union_all(its).convex_hull if its else None


def _to_the_edge(pcb, shape, away=None, beside=0.0, before=0.0):
    """SHAPE with all of the board that lies between it and the edge it stands at, BESIDE mm round it and BEFORE mm before it on the board's side. That edge is the nearest one, or lies in
    the direction AWAY (dx, dy) from what the antenna belongs to"""
    import math
    import shapely
    from shapely.affinity import translate
    ring = getattr(pcb.board_info, 'board_outline', None) or []
    board = shapely.Polygon(ring).buffer(0) if len(ring) > 2 else shapely.box(*pcb.board_info.board_bounds)
    board = max(getattr(board, 'geoms', [board]), key=lambda g: g.area)
    c, round_it = shape.centroid, shape.buffer(beside)
    if away is None:
        at = shapely.shortest_line(c, board.exterior).coords[-1]
        away = (at[0] - c.x, at[1] - c.y) if board.covers(c) else (c.x - at[0], c.y - at[1])     # (its middle may stand past the edge)
    long = math.hypot(*away)
    if long < 1e-6:
        return round_it.intersection(board)
    ux, uy = away[0] / long, away[1] / long
    along = lambda ring: [(x - c.x) * ux + (y - c.y) * uy for x, y in ring.coords]                        # noqa: E731
    back, front, past = min(along(shape.exterior)), max(along(shape.exterior)), max(along(board.exterior)) + 1
    ahead = shapely.LineString([(c.x, c.y), (c.x + ux * past, c.y + uy * past)]).intersection(board.exterior) if past > 0 else shapely.Point()
    far = c.distance(ahead) if board.covers(c) and not ahead.is_empty else 0.0
    if front < far < front + max(front - back, 2 * ANTENNA_BESIDE):       # (no farther off than the antenna is deep, or a strip of ground of no use to anything)
        round_it = shapely.union_all([shape, translate(shape, ux * (far - back), uy * (far - back))]).convex_hull.buffer(beside)
    # (cut off square, BEFORE mm off on the side the ground lies)
    size, d = math.dist(round_it.bounds[:2], round_it.bounds[2:]), back - before
    corner = lambda a, b: (c.x + ux * a - uy * b, c.y + uy * a + ux * b)                                  # noqa: E731
    return round_it.intersection(shapely.Polygon([corner(d, size), corner(d, -size), corner(d + 2 * size, -size), corner(d + 2 * size, size)])).intersection(board)


def _fed_from_below(pcb, ref, bodies):
    """the lesser side (mm) of the body of an antenna whose pads all stand in the middle of it, no nearer its rim than a quarter of its side; 0 of any other"""
    fp, b = pcb.footprints[ref], bodies.get(ref)
    pads = copper_pads(fp)
    if b is None or b.drawn_local is None or not pads:
        return 0.0
    x0, y0, x1, y1 = b.drawn_local
    w, h = (x1 - x0) / 4, (y1 - y0) / 4
    return 4 * min(w, h) if all(x0 + w <= p.local_x <= x1 - w and y0 + h <= p.local_y <= y1 - h for p in pads) else 0.0


def antenna_areas(pcb):
    """THE GROUND OF EACH ANTENNA, where nothing of another net belongs: [{'part': the antenna's or None, 'area': the shape no pour goes on, 'pour': on these layers, 'under': the shape no
    other net's track goes through, 'track': on these layers, 'vias': whether a via may stand there, 'nets': its own nets by name, 'why'}].

    As recorded (circuit_record: a row's `area`, as it is given), else from the antenna itself: a part, copper that a part draws (pour_last.printed_antennas), the free end of a radio module
    (module_ends). `under` is the antenna with what lies between it and the board's edge, `area` that and ANTENNA_BESIDE and ANTENNA_BEFORE round it. On a layer where the board's designer drew a rule
    area over it, that says how far the pours keep off. Under the end of a module tracks may go: designers lead as many through as the router does. An antenna fed from below its middle is a
    patch, which stands on ground: only its own face is closed, to tracks alone, for its designer comes up through that ground to the other layers wherever he likes; or, a small one, the pad
    of a wire, and has no ground of its own at all"""
    import shapely
    from pour_last import printed_antennas
    said, out, layers = on_record(pcb, 'antenna'), [], list(pcb.board_info.copper_layers or ())
    rows = said if said is not None else [{'part': ref, 'why': an_antenna(ref, fp)} for ref, fp in sorted(pcb.footprints.items()) if an_antenna(ref, fp)]
    rows = [r for r in rows if r.get('area') or r.get('part') in pcb.footprints and not a_coax_socket(r['part'], pcb.footprints[r['part']]) and not PLUG_REF.match(_plain_ref(r['part']))]
    ends = {ref: shape for ref, shape, _deep in module_ends(pcb)} if said is None or any(not r.get('area') for r in rows) else {}
    bodies = _bodies(pcb) if any(not r.get('area') for r in rows) else {}
    ruled = [(k['layers'], shapely.Polygon(k['polygon']).buffer(0)) for k in pcb.board_info.keepouts if not k.get('copper_pour_allowed', True) and len(k['polygon']) > 2]

    def add(ref, shape, why, pour=layers, track=layers, away=None, vias=False):
        out.append({'part': ref, 'area': _to_the_edge(pcb, shape, away, ANTENNA_BESIDE, ANTENNA_BEFORE), 'under': _to_the_edge(pcb, shape, away),
                    'pour': [l for l in pour if not any(l in on and k.intersection(shape).area > shape.area / 2 for on, k in ruled)], 'track': list(track), 'vias': vias,
                    'nets': {p.net_name for p in pcb.footprints[ref].pads if p.net_name} if ref else set(), 'why': why})

    def module(ref, why):
        shape, pads = ends.pop(ref), copper_pads(pcb.footprints[ref])
        away = [v - sum(getattr(p, k) for p in pads) / len(pads) for v, k in ((shape.centroid.x, 'global_x'), (shape.centroid.y, 'global_y'))]
        add(ref, shape, why, track=(), away=max(((away[0], 0), (0, away[1])), key=lambda q: abs(sum(q))))
    for row in rows:
        ref = row.get('part')
        if row.get('area'):
            shape = shapely.Polygon(row['area']).buffer(0)
            out.append({'part': ref, 'area': shape, 'under': shape, 'pour': layers, 'track': layers, 'vias': False, 'nets': set(row.get('nets') or ()), 'why': row['why']})
        elif ref in ends:
            module(ref, row['why'])
        else:
            shape, side = _covers(pcb, ref, bodies), _fed_from_below(pcb, ref, bodies)
            if shape is not None and shape.geom_type == 'Polygon' and (side == 0 or side >= PATCH_MM):
                add(ref, shape, row['why'], **(dict(pour=(), track=[pcb.footprints[ref].layer], vias=True) if side else {}))
    if said is None:
        for ref in sorted(ends):
            module(ref, 'a radio module by its name or description: the free end of its body')
        for hull in printed_antennas(pcb):
            if not any(a['under'].intersection(hull).area > hull.area / 2 for a in out):
                add(None, hull, 'copper drawn as an antenna is')
    return out


#: The parts beside crystals and oscillators that nothing foreign goes through: what the table of roles (placement.roles) calls a coil, and what names itself a filter, a
#: choke, a balun or a transformer
_FILTER_REF = re.compile(r'(?:FL|FLT|CMC|BPF|LPF|HPF|SAW|TR?|XFMR)_?\d', re.I)
_FILTER = re.compile(r'(?<![a-z])saw(?![a-z])|filter|balun|choke|transformer|common.?mode', re.I)


def _holds_a_field(ref, fp):
    """what calls the part a coil, a filter, a choke or a transformer, in a word, or ''. A bead is none: it turns what it filters into heat"""
    from placement.roles import infer_role
    role, name = infer_role(fp, ref, None)['role'], (fp.footprint_name or '').replace('_', ' ')
    if role == 'inductor' and len(copper_pads(fp)) <= 4 and '@' not in (fp.value or ''):
        return 'coil'
    if role in ('ferrite bead', 'capacitor', 'resistor', 'test point', 'switch') or len(copper_pads(fp)) < 2:
        return ''
    said = _FILTER.search(name) or _FILTER.search(fp.value or '')
    return said.group(0).lower() if said and (_FILTER_REF.match(_plain_ref(ref)) or re.match(r'(?:L|U|F|X|Y|E)_?\d', _plain_ref(ref))) else ''


def quiet_areas(pcb):
    """THE GROUND THAT OTHER NETS KEEP OUT OF, as regions of the routing steps (net_keepouts): the gap between the pads of each part that resonates, filters or holds a field, or that a radio line
    goes through, on the face it stands on, as far as the pads' copper reaches, so that it asks no distance of its own; and the ground under each antenna (antenna_areas), on every layer. Closed to the tracks and the vias of
    every net but the part's own; between the pads of a part the grounds go as well, and under a patch antenna, but no other antenna works over ground. A net that has a pad of its own in there
    keeps its way in.

    A wish of the router, as the short ways of a converter are (net_keepouts.derive_converter_ways), and no rule of the board: what a route run leaves open for it is
    finished through it (net_keepouts.handed_on), and no report names copper found there"""
    import shapely
    from net_keepouts import _pad_copper_rings
    from paste_apertures import pad_on_copper_side
    clocks, in_line = {r['part'] for r in crystals(pcb) if r.get('part')}, {ref for r in antennas(pcb) for ref in r.get('series') or ()}
    parts = {ref: 'clock' if ref in clocks else _holds_a_field(ref, fp) or ('radio line' if ref in in_line else '') for ref, fp in sorted(pcb.footprints.items())}
    parts, areas = {ref: kind for ref, kind in parts.items() if kind}, []
    names = {i: n.name for i, n in pcb.nets.items() if i and n.name}
    ground = {names[i] for i in roles_of(pcb)[0] if i in names}
    for ref, kind in parts.items():
        fp = pcb.footprints[ref]
        face, pads = fp.layer, copper_pads(fp)
        if sum(p.drill > 0 for p in pads) > 2:
            continue
        copper = [shapely.Polygon(r).buffer(0) for p in pads if pad_on_copper_side(p, face) for r in _pad_copper_rings(p) if len(r) > 2]
        area = shapely.union_all(copper).convex_hull if len(copper) > 1 else None
        if area is not None and area.geom_type == 'Polygon' and not area.is_empty:
            areas.append((f'the ground between the pads of {ref}', area, [face], {p.net_name for p in pads if p.net_name} | ground, (ref, kind), False))
    for a in antenna_areas(pcb):
        what = a['part'] or 'an antenna drawn in copper'
        areas += [(f'the ground under {what}', g, a['track'], a['nets'] | (ground if a['vias'] else set()), (what, 'antenna'), a['vias']) for g in getattr(a['under'], 'geoms', [a['under']]) if a['track'] and g.geom_type == 'Polygon' and not g.is_empty]
    if not areas:
        return []
    out = []
    for name, area, layers, own, quiet, vias in areas:
        (x0, y0, x1, y1), inside = area.bounds, set()
        for i, its in pcb.pads_by_net.items():
            if i in names and names[i] not in own and any(
                    p.component_ref != quiet[0] and x0 <= p.global_x <= x1 and y0 <= p.global_y <= y1 and any(pad_on_copper_side(p, l) for l in layers) and area.covers(shapely.Point(p.global_x, p.global_y))
                    for p in its):
                inside.add(names[i])
        out.append({'name': name, 'rule': None, 'polygon': list(area.exterior.coords)[:-1], 'holes': [list(r.coords)[:-1] for r in area.interiors], 'layers': set(layers), 'tracks_allowed': False,
                    'vias_allowed': vias, 'nets': frozenset(names.values()) - own - inside, 'clearance': 0.0, 'wish': True, 'quiet': quiet})
    return out
