"""Which parts of a board are a CARD'S EDGE: rows of contact fingers, the board's own copper, that plug into a socket -- an M.2 or a SODIMM module,
a PCI Express card, a cartridge.

WHERE IT IS KNOWN FROM. KiCad's own edge footprints say it: their pads are of the type `connect` (placement.part_class.is_card_fingers), or the footprint is
no part at all (placement.floorplan.is_board_copper_plug). Of one drawn with plain pads nothing on the board says it, and its shape is no proof: a connector
soldered at the edge has the same two rows. The skill find-high-speed-nets, which looks up what each part is, records it (save_card_edges), as it records how
equally long the lines of a link have to be (fast_nets.save_length_groups).

WHAT FOLLOWS FROM IT, alike for both: no via in a finger or between two of them, each finger's column for its own net alone, and its way out kept
(net_keepouts.derive_contact_fingers, derive_finger_bands). Every step reads it there, and check_drc.
"""

SAID_BY = 'find-high-speed-nets'


def save_card_edges(board_path, parts, live=None, pcb=None):
    """Record on the board which of its parts are a card's edge: PARTS {reference: what it is and where that is known from}, all of them: this replaces
    what was recorded, and {} takes it back. Into the project of the file BOARD_PATH, or into LIVE, the board open in KiCad, whose PCBData PCB is. ValueError, with
    all that is wrong, where a part is not on the board, has no pads that could be fingers, or nothing says what it is"""
    from protected_nets import persist_card_edges, pro_path_for_board
    if pcb is None:
        from kicad_parser import parse_kicad_pcb
        pcb = parse_kicad_pcb(board_path)
    wrong = []
    for ref, why in parts.items():
        fp = pcb.footprints.get(ref)
        if fp is None:
            wrong.append(f'no part {ref!r} on the board')
        elif sum(not p.drill for p in fp.pads) < 2:
            wrong.append(f'{ref}: it has no pads without a hole, so no fingers')
        if not isinstance(why, str) or not why.strip():
            wrong.append(f'{ref}: say what card edge it is, and where that is known from')
    if wrong:
        raise ValueError('; '.join(wrong))
    return persist_card_edges(pro_path_for_board(board_path) if board_path else '',
                              {ref: {'why': why.strip(), 'by': SAID_BY} for ref, why in parts.items()}, board=live)


def recorded(pcb_data):
    """{reference: {'why': what it is, 'by': who said so}} of the parts of the board that are on record as a card's edge"""
    from protected_nets import read_card_edges_for_pcb_data
    return {ref: r for ref, r in read_card_edges_for_pcb_data(pcb_data).items() if ref in (getattr(pcb_data, 'footprints', None) or {})}


def from_result(text):
    """({reference: what it is}, what of TEXT is none) of the end of a RESULT line of that skill, `J2=M.2 key B edge;J5=PCIe x4 edge` (the plugin's
    button: a run that may write nothing says it there)"""
    parts, rest = {}, []
    for word in (w.strip() for w in (text or '').split(';')):
        ref, _is, why = word.partition('=')
        if ref.strip() and why.strip():
            parts[ref.strip()] = why.strip()
        elif word:
            rest.append(word)
    return parts, rest
