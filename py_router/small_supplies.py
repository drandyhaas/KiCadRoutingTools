"""THE SMALL SUPPLIES, by what stands on them (list_nets.net_roles, which every step asks what a net is).

A supply is told by its name, by the power pins of two parts, or, from six pads on, by its capacitors and what stands
beside them. The small ones without a name -- a battery behind its fuse, a supply behind a bead or a switch, a
regulator's own core supply -- none of these tells, and they were laid as signals are. Of the nets left, one is a supply
when a supply's current runs through it: when something brings it and something takes it.

  * WHAT BRINGS IT: a part between it and another net that passes such a current (a coil, a bead, a fuse, a diode, a
    jumper, a switch, a transistor's channel, a resistor of LINK_OHMS and less), a chip's output, a connector. Where none
    of them is to be seen a capacitor to ground on the net answers for it, unless a larger RESISTOR stands between the net
    and a ground, or a net a capacitor holds. Such a resistor loses more than any track does, so that a wide one gains
    nothing, and what is behind it is a signal or takes next to nothing; so is one whose value cannot be read. (Of 26 nets
    of a chip's supply pin behind 2 to 2200 ohms designers had laid 2 wide, of 705 where something else leads there 416.)
  * WHAT TAKES IT: a chip's supply pin on a net of three pads and more, by the pin's type, or, on a chip of which no pin is
    typed so, by its function, or by the net's name where a capacitor holds it. No pin with the function of a ground, a gate,
    an enable, a reference or another signal takes it, whatever its type. Without such a pin, on a net of four pads and more
    that two capacitors to ground hold: a second part to pass it on to, a pin named as a supply's, or, where the pins say
    nothing, the net's name.
  * It is no REFERENCE, one that half of the pins and more take as such, and not the node between a converter and its coil
    (converters.nodes): that one has to be short before it is wide.

THE LINE IN FRONT OF A SUPPLY (`_feeds`) has no such pin: a terminal, a fuse, a jumper, and only behind them the supply that
all its current goes to. What takes the current there is THE NEXT PART IN SERIES ON THE WAY TO A SUPPLY, so it is asked from
the supplies outwards, part by part, whatever number of pads the net has:

  * behind a fuse, a bead, a coil or a current sensor a net is one of the supply's own, but for a coil's with a chip's pin on
    it that is no supply's: a converter's node.
  * a DIODE, A JUMPER, A SWITCH, A TRANSISTOR'S CHANNEL, THE WIRES OF A PLUG that has neither end on a ground stand before
    signals as often: a push button, an option's strap, a clamp. There the net has to have what
    brings the current, a connector, a battery or the next part in series, and NOTHING A SIGNAL HAS: no chip's pin but a
    supply's, no gate, no larger resistor, no LED, no row of such parts as a keyboard's. One that has both is left as it was,
    and named: `NetSigns.unsure`.
  * no RESISTOR, one of 0 ohms neither: it stands before an option as often as before a load. But ONE THAT A CHIP READS A CURRENT
    OVER (`_read`: sense_lines, by its value and the chip's two pins on it, or the board's record): what comes in at its one end
    goes out at the other, whatever the two nets are called, a load's current as well as a supply's. (Of 24 nets on 10 boards
    that nothing else told designers pour 22 and draw one wide; the last has nothing but the chip's pin on it.)

WHAT ONE PART OR THE NAME GIVES AWAY (`_sources`): a battery's pole; a plug's supply pin with something on the net that takes it
or passes it on; a capacitor of BULK_FARADS and more to a ground behind what brings a current, with nothing of a signal's
there; a name that begins with a + or a voltage, or that is a supply's as a whole between two parts that carry a current. A
voltage at the end of a name is as often the level of a signal: it counts with a capacitor or a power pin beside it.

THE OUTPUT OF A POWER STAGE (`_outputs`) is no supply and carries the same current: a load's. What tells it is what switches it: a
transistor's channel to a supply or a ground, output pins of one chip, or one called OUT, a relay; the resistor of an ohm or
less that its current runs on through; and what is behind a driver's coil. Not with a gate on it, nor with a chip's pin but
beside such a resistor or in a half bridge, where the chip senses; nor where a small capacitor couples it on, nor a radio
line. The circuit decides here before a name does: BAT+ and BAT-, OUT+ and OUT- read as a differential pair and are none.

WHAT AN AGENT PUT ON RECORD GOES FIRST (circuit_record's 'supply_line' and 'power_output'; the parts' roles of the power analysis):
all this is a guess from the board file, and is asked only where nothing is on record.

HOW GOOD THE GUESS IS, on the boards of designers: of 1281 nets it names on 312 of 618, which nothing told before, 77 of a
hundred are drawn half as wide again as that board's signals, at 0.4 mm and more, or poured; of the nets it leaves 14.
A wrong one costs a track as wide as its pads."""
import re

#: A resistor of this many ohms and less passes a supply's current; one of more than the second leads out of a net (a
#: pull-up, a sense line's divider), unless a supply is at its other end.
LINK_OHMS, PULL_OHMS = 1.0, 10000.0

#: What names a ground or a signal, beside the placer's own words for one.
_NO_SUPPLY = re.compile(r'GND|SHDN|GATE|MODE|EN\d?$|PWR_?(?:ON|OFF|OK|G|B|SW|LED)|GOOD|PHASE|FSW|FLT|FAULT|BTN')
_VOLTS = re.compile(r'\d+V')
_JUMPER, _ANTENNA = re.compile(r'(?:JP|SJ|NT)\d'), re.compile(r'(?:ANT|AE)\d')
#: A tie between two nets: a sense line's to the supply it measures, or two grounds'.
_TIE = re.compile(r'^NT\d|net[-_ ]?tie', re.I)


#: The size of a part's land, which stands beside its value as often as not, alone or with a letter: `R0402_4K7_1%` is 4k7. (`R0005` is none: half a milliohm)
_LAND = re.compile(r'01005|0201|0402|0603|0805|1206|1210|1812|2010|2512')


def ohms(value):
    """The resistance a part's value names, in ohms (`4k7`, `0R1`, `R010`, `R_200k_0402`, `680 Ohm`, `300µ`), or None"""
    value = re.sub('[µμ]', 'u', str(value or ''))
    v = re.sub(r'(?<=\d)\s+(?=[kKmMuR]?R)', '', re.sub(r'Ω|Ω|[oO]h?ms?\b', 'R', value.replace(',', '.')))
    plain = None
    for t in (x.rstrip('.') for x in re.split(r'[^A-Za-z0-9.]+', v)):
        m = re.fullmatch(r'(\d+(?:\.\d+)?|\.\d+)([kKMmuRr])(\d*)R?', t) or not _LAND.fullmatch(t.lstrip('R')) and re.fullmatch(r'()(R)(\d+)', t)
        if m:
            x = float((m[1] or '0') + ('.' + m[3] if m[3] and '.' not in m[1] else ''))
            return x * {'k': 1e3, 'K': 1e3, 'M': 1e6, 'm': 1e-3, 'u': 1e-6}.get(m[2], 1.0)
        # (a bare number, but no size of a land)
        if plain is None and re.fullmatch(r'\d+(?:\.\d+)?|\.\d+', t) and not _LAND.fullmatch(t):
            plain = float(t)
    return plain


def passes_on(fp):
    """is FP, whose reference calls it a resistor, a fuse (`30A FUSE`), or one a current is measured by: of LINK_OHMS and less, but not the 0 ohms
    of an option? What comes in at the one end then goes out at the other. (R330 alone says nothing: a third of an ohm to one, an LED's 330 to the next)"""
    return 'fuse' in f'{fp.value} {fp.footprint_name}'.lower() or 0 < (ohms(fp.value) or 0) <= LINK_OHMS and not re.fullmatch(r'R[1-9]\d\d', str(fp.value).strip())


def farads(value):
    """The capacitance a part's value names, in farads (`4u7`, `10uF/25V`, `0.1 uF`, `T47u`), or None"""
    v = re.sub('[µμ]', 'u', str(value or '').replace(',', '.'))
    m = re.search(r'(?<![\d.])(\d+(?:\.\d+)?)\s?([pnum])(\d*)(?![a-zA-EG-Z])', v)
    return float(m[1] + ('.' + m[3] if m[3] and '.' not in m[1] else '')) * {'p': 1e-12, 'n': 1e-9, 'u': 1e-6, 'm': 1e-3}[m[2]] if m else None


_SERIES = re.compile(r'(?:F|FU|FB|L)\d')
#: ...and a choke of two lines, which as often has another reference: CM1, FL2, T3
_CHOKE = re.compile(r'common.?mode|choke', re.I)

#: What is a battery, by its reference or by its value and package, and what is a relay.
_BATTERY = re.compile(r'(?:BT|BAT)\d'), re.compile(r'batter|18650|26650|14500|li-?po|\bcr20\d\d|\bcr123|coin.?cell', re.I)
_RELAY = re.compile(r'K\d'), re.compile('relay', re.I)
#: A bridge rectifier by its value or its package, where its pins do not say + and -.
_BRIDGE = re.compile(r'diode.?bridge|bridge.?rect|(?<![A-Za-z\d])(?:MB\d{1,2}[SMF]|D[BF]\d{2,3}S?\d?|KBP\d+|GBU\d+|ABS\d+)(?![A-Za-z])', re.I)

#: What is a plug by its reference, where nothing else tells it, and the name of a line at radio frequency or of a field bus.
_PLUG = re.compile(r'(?:P|CN|CON|CONN|TB)\d')
_RADIO = re.compile(r'(?:^|[_\- ])(?:(?:RF|ANT)(?![a-z])|(?:RS-?(?:232|422|485)|CAN|LIN)[_-]?[A-Z]?(?![A-Za-z]))')

#: A capacitor of this many farads and more to a ground holds a supply: no signal has one so large.
BULK_FARADS = 4.7e-6

#: A name that begins with a voltage: 5V0_SYS, 3V3, P12V, 1.8V, 24VAC, V1P8.
_VOLTS_FIRST = re.compile(r'P?\d+(?:\.\d+)?V(?:[AD]C)?\d*(?![A-Z0-9])|V\d+[VP]\d+(?![A-Z0-9])|\d+P\d+V(?![A-Z0-9])')

#: A whole name that says a supply, where two parts on the net carry a current and no chip drives it: VSYS, V_EXT, SERVO_PWR, LIPO_RAW.
_SUPPLY_NAME = re.compile(
    r'[+\-]?(?:V_?(?:BATT?|BATTERY|PACK|LIPO|RAW|SUPPLY|SYS|USB|EXT|MOT|MOTORS?|SOLAR|MAIN|SERVOS?|PWR|POWER|PP|CHR?G|LEDS?|HEAT|BED|FAN|M|S|IN|OUT|PV|DC|HV|PANEL|PUMP)'
    r'|BATT?|BATTERY|PACK|LIPO|RAW|SUPPLY|SOLAR|PANEL|PV|HV|(?:[A-Z0-9]+_)*(?:PWR|POWER))(?:_?(?:RAW|IN|INPUT|OUT|P|N|POS|NEG|PLUS|MINUS|SW|FUSED|PROT|SAFE|FILT)|[+\-])?')

#: The pin by which a converter senses its own output.
_FEEDBACK = re.compile(r'V?FB\d?|VSENSE|VOS')

#: The output of a driver or an amplifier, by its pin: OUT, OUTA, OUT2, OUTPL, VOUT, AOUT1, OA1. (No DOUT, TXOUT, RFOUT: a signal's.)
_OUT_PIN = re.compile(r'V?OUT(?:PUT)?_?[A-D]?_?[0-9]?[PNLR+\-]*|[A-D]_?OUT_?\d?|O[A-D]\d')

#: The two gates of a power block, both transistors of a half bridge in one case (letters alone: T_{G} is TG).
_TOP_GATE, _LOW_GATE = {'TG', 'GT', 'GH', 'HG', 'UG'}, {'BG', 'GB', 'GL', 'LG'}

#: The types of a pin that drives its net.
_DRIVES = {'output', 'power_out', 'tri_state', 'open_collector', 'open_emitter'}


class _Stands:
    """HOW EACH PART STANDS ON A NET, for what tells a net by the parts on it. `way(ref, net id)` gives (kind, the other nets the current
    goes on to, the part's pads on the net):
      None      beside it: a decoupling capacitor, a test point, a net tie, a resistor of more than PULL_OHMS (a sense line's divider)
      'signal'  a larger resistor, one whose value cannot be read, an LED, a crystal, an antenna, a coaxial socket
      'battery' one, by its reference, its value or its package
      'plug'    a connector; a jack, which has a ground at its other end
      'channel', 'gate'    a transistor's, one of an array too, and a power block's: on the line it drives it leads to a supply and to a ground
      'series'  a fuse, a bead, a coil, a current sensor by its pins (IP+ and IP-, or IN+ and IN- with two pads and more each)
      'link'    a diode, a jumper, a switch, a resistor of LINK_OHMS and less, a plug of two nets neither of which is a ground (what
                enters at one leaves at the other: a switch on wires, a fuse in its holder)
      'bridge'  a bridge rectifier, between all four of its nets; + and -, where its pins have those names, are a 'battery's poles
      'relay'   its coil or its contacts, each with the others of its own kind: the coil's are those a diode joins or a transistor to a ground switches
      'load'    any other part of two nets at most: a motor, a buzzer
      'chip'    any other
    A part that the board's power analysis has on record (power_paths.save_power_analysis: an agent looked it up) is what that says:
    a source is a 'battery', a pass-through 'series' (a transistor stays a 'channel'), a shunt stands beside the net"""

    def __init__(self, pcb, role, ground):
        from list_nets import copper_pads
        from placement.grouping import CONNECTOR_ROLES
        from power_paths import load_power_analysis
        self.pcb, self.role, self.ground, self.plugs, self.parts = pcb, role, ground, CONNECTOR_ROLES, {}
        self.recorded = {ref: said.get('role') for ref, said in load_power_analysis(pcb)[0].items()}
        self.nets_of = {ref: {p.net_id for p in copper_pads(fp.pads) if p.net_id > 0} for ref, fp in pcb.footprints.items()}

    def on(self, i):
        """[(ref, kind, other nets, pads)] of the parts on net I that do not stand beside it"""
        refs = sorted({p.component_ref for p in self.pcb.pads_by_net.get(i, ())} & self.pcb.footprints.keys())
        return [(ref, *way) for ref in refs for way in [self.way(ref, i)] if way[0]]

    def way(self, ref, i):
        kind, far, here = self._by_the_board(ref, i)
        said = self.recorded.get(ref)
        if kind and said == 'shunt':
            kind = None
        elif kind and said == 'pass_through' and kind not in ('gate', 'channel') and len(far) == 1:
            kind = 'series'
        elif kind in ('plug', 'link', 'chip') and said == 'power_source' and (self.role[ref] in self.plugs or self.role[ref] == 'unknown'):
            kind = 'battery'
        return kind, far, here

    def carries(self, pad):
        """can a supply's or a load's current run through PAD of its part? Not through a capacitor's, a larger resistor's, an LED's, a test point's, nor a
        transistor's gate; through a net tie's it does, though the tie stands beside the net for all that tells one by its parts"""
        from placement.roles import pin_function_name
        ref = pad.component_ref
        if ref not in self.role or self.role[ref] == 'capacitor':
            return False
        part, kind = self._part(ref), self.way(ref, pad.net_id)[0]
        if part.tie:
            return True
        if kind == 'gate':
            name = pin_function_name(pad)
            return name[0] not in 'BG' if name[:1].isalpha() else len(part.pads) > 3 or str(pad.pad_number) != '1'
        return kind not in (None, 'signal')

    def _part(self, ref):
        """what is the same on every net of part REF"""
        from types import SimpleNamespace
        from crystals_and_antennas import a_coax_socket, an_antenna
        from list_nets import copper_pads
        from placement.groups import is_decoupling_cap
        from placement.roles import pin_function_name
        if ref not in self.parts:
            fp, role, on, by_name = self.pcb.footprints[ref], self.role[ref], {}, {}
            pads, words = copper_pads(fp.pads), f'{fp.value} {fp.footprint_name}'
            fuse, tie = 'fuse' in words.lower(), bool(_TIE.search(f'{ref} {words}'))
            for p in pads:
                on.setdefault(p.net_id, []).append(p)
                by_name.setdefault(pin_function_name(p), []).append(p)
            # (a current sensor's: the current goes in at the one and out at the other. An amplifier has one pin of each name)
            through = [q for name, q in by_name.items() if name in ('IP+', 'IP-') or name in ('IN+', 'IN-') and min(len(by_name.get(n, ())) for n in ('IN+', 'IN-')) > 1]
            r = ohms(fp.value) if role == 'resistor' and not (fuse or _RELAY[1].search(words)) else 0.0           # (some call a relay R1)
            self.parts[ref] = SimpleNamespace(
                pads=pads, on=on, words=words, fuse=fuse, tie=tie, jumper=_JUMPER.match(ref) or 'jumper' in words.lower(),
                beside=role == 'test point' or is_decoupling_cap(fp, ref) or r is not None and r > PULL_OHMS or tie,
                signal=r is None or r > LINK_OHMS or role in ('led', 'crystal') or an_antenna(ref, fp)
                or len(self.nets_of[ref]) < 3 and a_coax_socket(ref, fp),
                kinds={pin_function_name(p).rstrip('0123456789') for p in fp.pads} - {''}, through={p.net_id for q in through for p in q})
            it = self.parts[ref]
            # (a driver, or a converter's chip, has gates' pins too, and more beside them than a supply, a ground and the line between)
            word = lambda p: re.sub('[^A-Z]', '', pin_function_name(p))                                                           # noqa: E731
            it.gates = {p.net_id for p in pads if word(p) in _TOP_GATE | _LOW_GATE}
            it.block = len(self.nets_of[ref]) == 5 and all(any(word(p) in g for p in pads) for g in (_TOP_GATE, _LOW_GATE))
            it.bridge = role == 'diode' and len(self.nets_of[ref]) == 4 and ({'+', '-'} <= it.kinds or bool(_BRIDGE.search(words)))
        return self.parts[ref]

    def _coil(self, ref):
        """the nets of the relay REF that its coil stands on, as far as what drives it tells. (Of 48 relays on designers' boards both ends of 31, and of 8 the end that is switched: the other is
        a supply by its name)"""
        its = self.nets_of[ref]

        def drives(q):
            on = self.nets_of[q]
            return self.role[q] == 'diode' and len(on) == 2 and on <= its or self.role[q] in ('transistor', 'npn/pnp transistor') and bool(on & self.ground)
        return {i for i in its for q in {p.component_ref for p in self.pcb.pads_by_net.get(i, ())} & self.role.keys() - {ref} if drives(q)}

    def _by_the_board(self, ref, i):
        from placement.roles import _TRANSISTOR_PINS, pin_function_name
        part, role, far = self._part(ref), self.role[ref], self.nets_of[ref] - {i}
        here, words, jumper, kinds, through = part.on.get(i, []), part.words, part.jumper, part.kinds, part.through
        if not here or part.beside:
            return None, far, here
        if part.signal:
            return 'signal', far, here
        if part.bridge:
            return 'battery' if pin_function_name(here[0]) in ('+', '-') else 'bridge', far, here
        if len(far) <= 2 and (_BATTERY[0].match(ref) or _BATTERY[1].search(words)):
            return 'battery', far, here
        if not jumper and (role in self.plugs or role == 'unknown' and (_PLUG.match(ref) or len(far) == 1 and far <= self.ground)):
            return 'link' if len(far) == 1 and i not in self.ground and not far <= self.ground else 'plug', far, here
        if len(far) > 1 and (_RELAY[0].match(ref) or _RELAY[1].search(words)):
            coil = self._coil(ref)
            return 'relay', far & coil if i in coil else far - coil, here
        if part.block:
            return 'gate' if i in part.gates else 'channel', far - part.gates, here
        # (one has a gate or a base: the protection diodes of two lines in one case are C1, C2, C3)
        if len(far) <= 2 and (role in ('transistor', 'npn/pnp transistor') or kinds & {'G', 'B'} and kinds <= _TRANSISTOR_PINS) or kinds in ({'G', 'D', 'S'}, {'B', 'C', 'E'}):
            name = lambda p: pin_function_name(p) or p.pad_number                                                               # noqa: E731
            ends = [p for p in here if name(p)[:1] not in 'BG1']
            which = {name(p)[1:] for p in ends} if len(far) > 2 else None                      # (of an array: the same transistor's)
            return ('channel' if len(ends) == len(here) else 'gate'), {
                p.net_id for p in part.pads if p.net_id > 0 and name(p)[:1] not in 'BG1' and (which is None or name(p)[1:] in which)} - {i}, here
        if role in ('inductor', 'ferrite bead') or _SERIES.match(ref) or _CHOKE.search(words) or part.fuse and len(far) == 1 or i in through:
            return 'series', through - {i} or far, here
        if len(far) <= 1 and (role in ('diode', 'resistor') or kinds == {'A', 'K'}) or len(far) <= 2 and (role == 'switch' or jumper):
            return 'link', far, here
        return ('chip' if len(far) > 1 else 'load'), far, here


def stands_on(pcb, grounds=None):
    """_Stands of PCB, whose GROUNDS (net names) are the board's where the caller does not know them"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    from list_nets import board_grounds
    from placement.roles import infer_role
    grounds = set(board_grounds(pcb) if grounds is None else grounds)
    return _Stands(pcb, {ref: infer_role(fp, ref, None)['role'] for ref, fp in pcb.footprints.items()}, {i for i, n in pcb.nets.items() if n.name in grounds})


def _sources(pcb, supplies, leave, legs, stands, says, signal, lines=True):
    """{net id: why} of the supplies that one part or their name gives away: what a current comes in by, or is held on. SUPPLIES (net
    ids), LEAVE, STANDS, SAYS: as _feeds has them; LEGS: the names of the nets taken for a leg of a differential pair, of which
    a voltage in the name tells nothing here; SIGNAL(name): that name says a signal. LINES False: not those a
    current comes in by, which are on record"""
    from list_nets import names_a_signal
    from placement.groups import is_decoupling_cap
    from placement.roles import pin_function_name
    out = {}
    for i, n in pcb.nets.items():
        own = bool(n.name) and not n.name.startswith('Net-(')
        if (not i or not n.name or i in supplies or i in stands.ground or n.name in leave or len(pcb.pads_by_net.get(i, ())) < 2
                or own and (names_a_signal(n.name) or n.name.startswith('unconnected-'))):
            continue
        on, name = stands.on(i), n.name.split('/')[-1].upper()
        given, whole = own and n.name not in legs and not signal(name), own and not signal(name) and _SUPPLY_NAME.fullmatch(name)
        if given and (name[0] == '+' or _VOLTS_FIRST.match(name)):
            out[i] = 'its name begins with a ' + ('+' if name[0] == '+' else 'voltage')
            continue
        kinds = {ref: kind for ref, kind, _far, _here in on}
        pole = next((ref for ref, kind in kinds.items() if kind == 'battery'), None)
        # (a plug's fast pins are typed as power as often as not, so the leg of a pair needs a pin that calls itself a supply's)
        pin = next((f'{ref} pin {pin_function_name(p) or p.pad_number}' for ref, kind, _far, here in on if kind == 'plug' for p in here if says(p, n.name not in legs)), None)
        signals = any(kind in ('signal', 'gate') or kind == 'chip' and any(says(p) is False and not _FEEDBACK.fullmatch(pin_function_name(p)) for p in here)
                      for _r, kind, _far, here in on)
        driven = any(kind == 'chip' and set((p.pintype or '').split('+')) & {*_DRIVES - {'power_out'}, 'bidirectional'} for _r, kind, _far, here in on for p in here)
        passes = [ref for ref, kind in kinds.items() if kind in ('plug', 'battery', 'link', 'series', 'channel')]
        caps = [ref for ref in sorted({p.component_ref for p in pcb.pads_by_net[i]} & pcb.footprints.keys())
                if is_decoupling_cap(pcb.footprints[ref], ref) and stands.nets_of[ref] & stands.ground]
        large = next((ref for ref in caps if (farads(pcb.footprints[ref].value) or 0) > BULK_FARADS - 1e-9), None)
        typed = any({'power_in', 'power_out'} & set((p.pintype or '').split('+')) for p in pcb.pads_by_net[i])
        if pole and lines:
            out[i] = f'the pole of {pole}'
        elif pin and lines and (len(passes) > 1 or any(kind == 'chip' and False not in map(says, here) for _r, kind, _f, here in on)):
            out[i] = pin
        elif large and passes and not signals:
            out[i] = f'{large}, {pcb.footprints[large].value}, behind {passes[0]}'
        elif whole and not driven and sum(kind != 'signal' for kind in kinds.values()) > 1:
            out[i] = 'its name reads as a supply'
        # (a voltage elsewhere in the name is the level of a signal as often: A15_5V)
        elif given and any(_VOLTS_FIRST.fullmatch(word) for word in re.split(r'[_\-. ]', name)) and (typed or any((farads(pcb.footprints[ref].value) or 1e-7) >= 1e-8 for ref in caps)):
            out[i] = f"a voltage in its name, and {'a pin typed as power' if typed else caps[0] + ' to a ground'}"
    return out


def _feeds(pcb, supplies, leave, stands, says, gives, named):
    """({net id: why} of the nets in series in front of SUPPLIES (net ids), {net id: why it is not sure}). LEAVE: the names of nets
    that are something else; STANDS: a _Stands; SAYS, GIVES, NAMED: what a pin says of itself and a net's name (small_supplies)"""
    from list_nets import names_a_signal
    role, ground, at = stands.role, stands.ground, {}
    for i, n in pcb.nets.items():
        if (not i or not n.name or i in supplies or i in ground or n.name in leave or len(pcb.pads_by_net.get(i, ())) < 2
                or not n.name.startswith('Net-(') and names_a_signal(n.name)):
            continue
        sure, maybe, brings, against, told = [], [], [], [], named(n) is True     # (TOLD: by its name, or by a connector's pin)
        for ref, kind, far, here in stands.on(i):
            if kind in ('signal', 'gate'):
                against.append(ref)
            elif kind in ('plug', 'battery'):
                said = {says(p) for p in here}
                told |= True in said or kind == 'battery' or bool(far) and role[ref] == 'unknown'
                (against if False in said and kind == 'plug' else brings).append(ref)
            elif kind in ('series', 'bridge'):
                sure += [(ref, j) for j in sorted(far - ground)] if len(far) == 1 or kind == 'bridge' else []
            elif kind in ('channel', 'link') and role[ref] != 'resistor':
                (sure if stands.recorded.get(ref) == 'pass_through' else maybe).extend((ref, j) for j in sorted(far - ground))
            elif kind == 'chip':
                said = [says(p) for p in here]
                (brings if any(map(gives, here)) else against if set(said) != {True} else []).append(ref)
        # (a transistor to a ground: the other end of a load, _outputs)
        if (sure or maybe) and not any(kind == 'channel' and far & ground for _ref, kind, far, _here in stands.on(i)):
            at[i] = sure, maybe, brings, against, told
    out, unsure, found = {}, {}, True
    fed = {i for i, (_s, _m, brings, against, _t) in at.items() if brings and not against}           # (where the current comes from)
    while found:
        more = {i for i, (sure, maybe, _b, against, _t) in at.items() if i not in fed and not against and any(j in fed for _ref, j in sure + maybe)}
        fed, found = fed | more, bool(more)
    found = True
    while found:
        found = False
        for i, (sure, maybe, brings, against, told) in at.items():
            if i in out:
                continue
            chips = [ref for ref in against + brings if len(stands.nets_of[ref]) > 2 and (role[ref] == 'integrated circuit' or re.match(r'IC\d', ref))]
            for ref, j in sure + maybe:
                if j not in supplies and j not in out:
                    continue
                # (in series: one way in and one out, by two parts, or by the two transistors of one; the wires of a plug where a current comes to them)
                ways = [(q, k) for q, k in sure + maybe if role[q] not in stands.plugs or k in fed or k in supplies or k in out]
                row = len({k for _q, k in ways}) if {role[q] for q, _k in ways} <= {'transistor', 'npn/pnp transistor'} else len({q for q, _k in ways})
                # (nothing on it but ways to two supplies and more: where they are chosen from)
                node = len({k for _q, k in ways}) > 1 and all(k in supplies or k in out for _q, k in ways)
                if (ref, j) in sure and (role[ref] != 'inductor' or not chips) or (ref, j) in maybe and (
                        told and (brings or row > 1) or not against and (row == 2 or node or row == 1 and brings and role[ref] != 'switch')):
                    out[i], found = f'in series with {pcb.nets[j].name} through {ref}', True
                    unsure.pop(i, None)
                    break
                if (ref, j) in maybe and brings:
                    unsure[i] = f'{ref} leads to {pcb.nets[j].name}' + (f', but {against[0]} stands on it' if against else '')
    return out, unsure


def _read(pcb, stands):
    """{resistor: (the chip, {net id: the parts there that bring the current or take it})} of those a chip reads a current over (sense_lines.over_resistors). One with an end where
    nothing does but the pins that read and what stands beside them is left out: no current runs through it"""
    from sense_lines import over_resistors
    out = {}
    for row in over_resistors(pcb, stands.ground):
        part, reads = row['part'], {row['part'], *(row.get('series') or ()), *((row['chip'], str(n)) for n in row['pins'])}
        on = {i: sorted({p.component_ref for p in pcb.pads_by_net.get(i, ()) if not {p.component_ref, (p.component_ref, str(p.pad_number))} & reads
                         and (stands.carries(p) or stands.role.get(p.component_ref) == 'led')}) for i in stands.nets_of.get(part, ())}
        if len(on) == 2 and all(on.values()):
            out[part] = row['chip'], on
    return out


def _beyond(read, known, but):
    """{net id: (the resistor, its chip, the net it comes from)} of the nets that the resistors READ (_read) join to those KNOWN (net ids), one after the other; BUT: none of these"""
    out, new = {}, True
    while new:
        new = {i: (ref, chip, j) for ref, (chip, on) in read.items() for i in on for j in on
               if j != i and (j in known or j in out) and i not in known and i not in out and i not in but}
        out.update(new)
    return out


def _outputs(pcb, supplies, leave, legs, stands):
    """{net id: why} of the nets that carry A LOAD'S CURRENT and are no supply, because a power switch drives them. SUPPLIES (net ids),
    LEAVE, STANDS: as _feeds has them; LEGS: the names of the nets taken for a leg of a differential pair"""
    from circuit_record import on_record
    from crystals_and_antennas import an_rf_pin, rf_classes
    from list_nets import names_a_signal
    from placement.roles import pin_function_name
    ground, role, at, out = stands.ground, stands.role, {}, {}
    # (no radio line: it has its width by its impedance)
    radio = {*rf_classes(pcb), *(net for row in on_record(pcb, 'antenna') or () for net in row.get('nets') or ())}

    def couples(i, on):
        """a small capacitor leads from net I on to a part that does not stand on it: what goes through it is a signal"""
        for ref in {p.component_ref for p in pcb.pads_by_net.get(i, ())} & pcb.footprints.keys():
            if role[ref] == 'capacitor' and (farads(pcb.footprints[ref].value) or 0) < BULK_FARADS:
                for j in stands.nets_of[ref] - {i} - ground - supplies:
                    if any(kind in ('chip', 'plug', 'gate', 'channel', 'series') and q not in on for q, kind, _f, _h in stands.on(j)):
                        return True
        return False
    typed = lambda p: bool(set((p.pintype or '').split('+')) & _DRIVES)                                 # noqa: E731
    mute = lambda p: (p.pintype or '') in ('', 'passive') and not pin_function_name(p)                    # noqa: E731
    for i, n in pcb.nets.items():
        if (not i or not n.name or i in supplies or i in ground or n.name in leave or len(pcb.pads_by_net.get(i, ())) < 2
                or not n.name.startswith('Net-(') and (names_a_signal(n.name) or _RADIO.search(n.name.split('/')[-1]))
                or i in radio or n.name in radio or any(map(an_rf_pin, pcb.pads_by_net[i]))):
            continue
        on = stands.on(i)
        if any(kind == 'gate' for _ref, kind, _far, _here in on) or couples(i, {ref for ref, _k, _f, _h in on}):
            continue
        r = at[i] = dict(ways=[], shunts=[], loads=[], coils=[], relays=[], chips=[], signal=False)
        # (a resistor to the gate of a transistor whose channel stands here holds that one shut, or open: it is no signal's)
        own = {p.net_id for ref, kind, _far, _here in on if kind == 'channel' for p in pcb.footprints[ref].pads if (pin_function_name(p) or '?')[0] in 'GB'}
        for ref, kind, far, here in on:
            if kind == 'channel':
                r['ways'].append((ref, far, {(pin_function_name(p) or '?')[0] for p in here}))
            elif kind == 'link' and role[ref] == 'resistor' and far & ground and ohms(pcb.footprints[ref].value):
                r['shunts'].append(ref)
            elif kind in ('plug', 'load', 'battery') or kind == 'link' and role[ref] in stands.plugs:
                r['loads'].append(ref)
            elif kind == 'series':
                r['coils'].append((ref, far))
            elif kind == 'relay':
                r['relays'].append(ref)
            elif kind == 'chip':
                r['chips'].append((ref, here))
            r['signal'] |= kind == 'signal' and not far <= own
    name = lambda ids: ', '.join(sorted(pcb.nets[j].name for j in ids))                                  # noqa: E731

    # (the plugs of a load: two to four nets, no ground and no supply, each net with one chip on it, the same one, that drives it)
    plugs = {ref: nets for ref, nets in stands.nets_of.items() if role[ref] in stands.plugs and 2 <= len(nets) <= 4 and nets <= at.keys()
             and not any(pcb.nets[j].name in legs for j in nets)}
    dry = {}
    for ref, nets in plugs.items():
        on = [at[j] for j in nets]
        if all(len(r['chips']) == 1 and not r['signal'] and plugs.keys() >= set(r['loads']) and (
                any(typed(p) or 'OUT' in pin_function_name(p) for p in r['chips'][0][1]) or len(r['chips'][0][1]) > 1 and all(map(mute, r['chips'][0][1])))
                for r in on) and len({r['chips'][0][0] for r in on}) == 1:
            dry.update(dict.fromkeys(nets, ref))

    def why(i, r):
        ways, chips, loads = r['ways'], r['chips'], r['loads'] + [ref for ref, _far in r['coils'] if role[ref] == 'inductor']
        rails = supplies | ground | out.keys()
        held = [(ref, far & rails) for ref, far, _end in ways if far & rails]
        # (to a ground over the resistor its current is measured by, as well)
        up, down = ({ref for ref, far, _end in ways if far & ids} for ids in (supplies, ground | {j for j, q in at.items() if q['shunts']}))
        ref, pads = chips[0] if len(chips) == 1 else (None, [])
        drives = sum(typed(p) or 'OUT' in pin_function_name(p) for p in pads)
        if r['shunts'] and (ways or chips or r['loads']):
            return f"the current of {[q[0] for q in ways + chips] and (ways + chips)[0][0] or r['loads'][0]} runs on through {r['shunts'][0]}"
        if r['relays'] and not chips:
            return f"the coil or a contact of {r['relays'][0]}"
        if loads and held and (not chips or up and down):
            return f"{loads[0]}, switched by {' and '.join(f'{q} to {name(ids)}' for q, ids in held[:2])}"
        # (two transistors that turn their back on each other stop a current both ways: a battery's, no signal's)
        if held and not chips and not r['signal'] and len({(q, j) for q, far, _end in ways for j in far}) == 2 and len(set().union(*(end for _q, _f, end in ways))) == 1:
            return f'in series with {name(held[0][1])} through {held[0][0]}, back to back'
        if loads and drives > 1:
            return f'{loads[0]}, driven by {drives} pins of {ref}'
        if i in dry:
            return f'{dry[i]}, a plug with no ground and no supply, driven by {ref}'
        # (a pin called OUT into a coil, or into a plug: but the leg of a pair whose pin names its side, + or -, is a signal's)
        if pads and all(_OUT_PIN.fullmatch(pin_function_name(p)) for p in pads) and role[ref] != 'crystal' and (
                r['coils'] or r['loads'] and not r['signal'] and not (pcb.nets[i].name in legs and pin_function_name(pads[0])[-1] in 'PN+-')):
            return f"{pin_function_name(pads[0])} of {ref} into {(r['coils'] or [r['loads']])[0][0]}"
        coil = next(((q, far & out.keys()) for q, far in r['coils'] if far & out.keys()), None)
        if coil and not chips:
            return f'behind {coil[0]}, from {name(coil[1])}'
        return None
    found = True
    while found:
        new = {i: w for i, r in at.items() if i not in out for w in [why(i, r)] if w}
        out.update(new)
        found = bool(new)
    return out


def small_supplies(pcb, signs, roles, legs=frozenset()):
    """{net name: why} of the supplies of PCB that ROLES, {net name: (role, why)}, leaves out. SIGNS: its list_nets.NetSigns, whose
    `feeds` are set to those in series in front of another supply, and `unsure` to those that may be such a one or a signal"""
    import _placer_path  # noqa: F401  (placement lives in py_placer/)
    import converters
    from circuit_record import on_record
    from list_nets import copper_pads, names_a_signal
    from net_queries import is_power_net_name, is_supply_pinfunction, is_supply_pintype
    from placement.grouping import CONNECTOR_ROLES, _NOT_RAIL, _RAIL_WORDS, owns_decaps, reads_as_rail
    from placement.groups import chip_refs, is_decoupling_cap, regulator_owners
    from placement.roles import _TRANSISTOR_PINS, pin_function_name
    from power_paths import _is_supply_pad, fed_by

    def fn(p):
        return re.sub(r'[~{}]', '', pin_function_name(p))

    def signal(name):
        return any(words.search(x) for words in (_NO_SUPPLY, _NOT_RAIL) for x in (name, name.replace('_', '')))

    def says(p, typed=True):
        """what the file says of a pin: True a supply's, by its type (TYPED) or its function, False a signal's, None neither"""
        if signal(fn(p)):
            return False
        # (behind a dot the placer's words for a rail miss the one of them every name with a V in front has: V1, VCTRL)
        bare = fn(p).replace('_', '')
        return _is_supply_pad(bare, p.pintype if typed else '') or bool(_RAIL_WORDS.search('.' + bare)) or None

    def named(n):
        """what the net's own name says, as `says`; None for one KiCad gave it"""
        name = n.name.split('/')[-1].upper()
        if name.startswith('NET-('):
            return None
        return not signal(name) and (name[0] in '+-' or reads_as_rail(name) or None)

    def gives(p):
        return 'power_out' in (p.pintype or '').split('+') or bool(says(p)) and 'OUT' in fn(p)
    out, taken, leave = {}, {}, {*roles, *(n['net'] for n in converters.nodes(pcb))}
    stands = stands_on(pcb, signs.grounds)
    ground, role = stands.ground, stands.role
    # (the pins placement.floorplan.supply_pins names, one sign for all of a chip: that module alone would add 5 MB to a process
    # that then waits for its steps)
    regulators, on_caps = regulator_owners(pcb), {p.net_id for ref, fp in pcb.footprints.items() if is_decoupling_cap(fp, ref) for p in fp.pads}
    for ref in sorted(chip_refs(pcb)):
        pins = [p for p in copper_pads(pcb.footprints[ref].pads) if p.net_id > 0 and p.net_name not in signs.grounds] if owns_decaps(pcb, ref) else []
        by_name = [p for p in pins if is_power_net_name(p.net_name) and p.net_id in on_caps]
        # (a chip none of whose pins is typed as what feeds it is fed by the pin whose name says so: a regulator with its VIN typed as an input)
        fed = [] if any('power_in' in (p.pintype or '') for p in pins) else [p for p in pins if fed_by(p.pinfunction)]
        pins = pins if ref in regulators else [p for p in pins if is_supply_pintype(p.pintype) or p in fed] or [
            p for p in pins if is_supply_pinfunction(p.pinfunction)] or by_name
        for p in pins:
            if says(p) or says(p) is None and (named(pcb.nets[p.net_id]) if pins is by_name else not (fn(p) or p.pintype)):
                taken.setdefault(p.net_id, ref)
    for i, n in pcb.nets.items():
        pads = copper_pads(pcb.pads_by_net.get(i, ()))
        if not i or not n.name or n.name in leave or len(pads) < 3 or not n.name.startswith('Net-(') and names_a_signal(n.name):
            continue
        caps, brings, behind, passes, ends, pins = 0, [], False, False, 0, []
        for ref in sorted({p.component_ref for p in pads} & pcb.footprints.keys()):      # (a pad put on the board by itself has no part)
            fp, here = pcb.footprints[ref], [p for p in pads if p.component_ref == ref]
            far = {p.net_id for p in copper_pads(fp.pads) if p.net_id > 0} - {i}
            if is_decoupling_cap(fp, ref):
                caps += bool(far & ground)
                continue
            r = ohms(fp.value) if role[ref] == 'resistor' else 0.0
            if r is None or r > LINK_OHMS:
                behind |= bool(far & ground) or any(
                    pcb.nets[k].name in signs.caps and (r is None or r <= PULL_OHMS or k in taken or named(pcb.nets[k]) or roles.get(pcb.nets[k].name)) for k in far)
                continue
            fns = {pin_function_name(p).rstrip('0123456789') for p in fp.pads} - {''}
            jumper = _JUMPER.match(ref) or 'jumper' in f'{fp.value} {fp.footprint_name}'.lower()
            if _ANTENNA.match(ref) or role[ref] in ('led', 'crystal'):
                continue
            if not jumper and (role[ref] in CONNECTOR_ROLES or role[ref] == 'unknown' and len(far) == 1 and far <= ground):
                brings, ends, pins = brings + [ref], ends + 1, pins + here   # (a battery, a jack: between the net and ground)
            elif role[ref] in ('transistor', 'npn/pnp transistor') or fns and fns <= _TRANSISTOR_PINS:
                if any((pin_function_name(p) or p.pad_number)[:1] not in 'BG1' for p in here):
                    brings, ends, passes = brings + [ref], ends + 1, True
            elif len(far) == 1 or role[ref] in ('resistor', 'diode', 'switch') or jumper:
                if far - ground:                                       # (a diode may as well be a clamp: it passes nothing on)
                    brings, ends = brings + [ref], ends + 1
                    passes |= role[ref] != 'diode' and (len(far) == 1 or role[ref] == 'resistor')
            elif far:
                brings, ends, pins = brings + [ref] * any(map(gives, here)), ends + 1, pins + here
        said, takers = [says(p) for p in pins], [p for p in pins if not gives(p)]
        if set(said) <= {None}:
            said.append(named(n))
        reference = takers and 2 * sum('REF' in fn(p) for p in takers) >= len(takers) and not any(_VOLTS.search(fn(p)) for p in pins)
        if (brings or caps and not behind) and not reference and (i in taken or len(pads) >= 4 and caps >= 2 and (
                True in said or passes and ends > 1 and False not in said)):
            out[n.name] = (f"through {', '.join(brings)}" if brings else 'held by a capacitor') + (
                f' to a supply pin of {taken[i]}' if i in taken else f', {caps} capacitors to ground')
    # WHAT THE BOARD'S RECORD SAYS OF THEM GOES FIRST (circuit_record: an agent found it out), and then nothing is read off the parts
    lines, stages = (on_record(pcb, kind) for kind in ('supply_line', 'power_output'))
    by_record = lambda rows: {i: row['why'] for row in rows for i, n in pcb.nets.items() if n.name in row['nets'] and i not in ground}      # noqa: E731
    known = {i for i, n in pcb.nets.items() if n.name in out or roles.get(n.name, ('',))[0] == 'supply'}
    sources = _sources(pcb, known, leave, legs, stands, says, signal, lines is None)
    known |= sources.keys()
    read, reads = _read(pcb, stands), {}
    left, name = {i for i, n in pcb.nets.items() if n.name in leave} | ground, lambda i: pcb.nets[i].name
    while True:
        feeds, unsure = _feeds(pcb, known, leave, stands, says, gives, named) if lines is None else (
            {i: why for i, why in by_record(lines).items() if i not in known}, {})
        more = _beyond(read, known | feeds.keys(), left) if lines is None else {}
        if not more:
            break
        known |= more.keys()
        reads.update({i: f'in series with {name(j)} through {ref}, over which {chip} reads the current' for i, (ref, chip, j) in more.items()})
    feeds.update(reads)
    outputs = _outputs(pcb, known | feeds.keys(), leave, legs, stands) if stages is None else by_record(stages)
    if stages is None:
        # (from a ground or another output through such a resistor, and what has neither at its other end)
        rest = known | feeds.keys() | left - ground
        for i, (ref, chip, j) in _beyond(read, outputs.keys() | ground, rest).items():
            outputs[i] = f'the current of {read[ref][1][i][0]} runs on through {ref}, over which {chip} reads it'
        outputs.update({i: f'the current of {on[i][0]} runs on through {ref}, over which {chip} reads it' for ref, (chip, on) in read.items() for i in on
                        if i not in outputs and i not in rest | ground})
    signs.sources, signs.feeds, signs.unsure, signs.outputs = (
        {pcb.nets[i].name: why for i, why in found.items()} for found in (sources, feeds, {i: why for i, why in unsure.items() if i not in outputs}, outputs))
    signs.recorded = {kind: found.by for kind, found in (('supply_line', lines), ('power_output', stages)) if found is not None}
    out.update(signs.sources)
    out.update(signs.feeds)
    # (what carries a current from one part to another: with two pads it is a line all the same; and one no chip draws on, or
    # with nothing but that chip and what feeds it, is a line whatever its pads: no rail)
    carry = lambda i: [kind for _ref, kind, _far, _here in stands.on(i) if kind != 'signal']                                        # noqa: E731
    signs.carried = {n.name for i, n in pcb.nets.items() if i and n.name and len(pcb.pads_by_net.get(i, ())) == 2 and len(carry(i)) == 2}
    signs.lines = {pcb.nets[i].name for i in {*sources, *feeds} for kinds in [carry(i)] if len(kinds) == 2 or len(kinds) > 1 and 'chip' not in kinds} | {
        pcb.nets[i].name for i in {*outputs, *reads}}
    return out
