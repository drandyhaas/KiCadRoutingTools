"""Tracks and vias at the pads of a net tie, by the order KiCad asks for the tie in.

A net tie (a Kelvin shunt, a jumper of copper) joins pads of different nets in
the part itself, and KiCad's DRC lets a track of one net touch the other's pad
where that lies on its own. But of a track and a pad it asks for the tie only at
the one whose uuid sorts LAST: a track whose uuid sorts after the pad's is a
"short of two nets" there, on the same copper. Uuids are random, so every second
such contact was reported. Measured with kicad-cli: 9.0.9, 10.0.0 and 10.0.5 do
so at every pad, 10.0.6 and 10.0.9 at all but a plain rectangle, 9.0.0 at none; a
track whose uuid sorts first is accepted by all six. (A via on a rounded pad is
reported in either order.)

So the tracks and vias that come near such a pad, and no others, get a uuid that
sorts before that pad's.
"""
import os
import re
import uuid


def uuid_before(other: str) -> str:
    """A random uuid that sorts before OTHER."""
    new, first = str(uuid.uuid4()), int(other[:8], 16)
    if first:
        return f'{int(new[:8], 16) % first:08x}{new[8:]}'
    return f'00000000-0000-4000-8000-{int(new[-12:], 16) % max(1, int(other[-12:], 16)):012x}'


def behind(pcb, clearance) -> list:
    """[(track or via, the uuid it has to sort before)]: those nearer than CLEARANCE(net, net) mm to a pad their net is
    tied to, and with a uuid that does not sort before it (or none yet)."""
    from check_drc import point_to_pad_distance, segment_to_pad_copper_distance
    from geometry_utils import via_on_layer
    from net_queries import expand_pad_layers
    ties, copper = {}, pcb.board_info.copper_layers
    for fp in pcb.footprints.values():
        for group in fp.net_tie_groups or ():
            pads = [p for p in fp.pads if p.pad_number in group and p.uuid]
            for net in {p.net_id for p in pads}:
                ties.setdefault(net, []).extend((p, set(expand_pad_layers(p.layers, copper))) for p in pads if p.net_id != net)
    out = []
    for item in (*pcb.segments, *pcb.vias):
        first = []
        for pad, layers in ties.get(item.net_id, ()):
            reach = clearance(item.net_id, pad.net_id)
            if hasattr(item, 'layer'):
                near = item.layer in layers and segment_to_pad_copper_distance(
                    item.start_x, item.start_y, item.end_x, item.end_y, pad) - item.width / 2 < reach
            else:
                near = any(via_on_layer(item, l) for l in layers if l in copper) and point_to_pad_distance(
                    item.x, item.y, pad) - item.size / 2 < reach
            if near:
                first.append(pad.uuid.lower())
        if first and not '' < (item.uuid or '').lower() < min(first):
            out.append((item, min(first)))
    return out


def behind_on(pcb, path: str) -> list:
    """`behind`, at the clearances of the project beside PATH"""
    from list_nets import board_default_netclass_clearance, net_clearance_map_by_id
    from routing_defaults import CLEARANCE
    base = board_default_netclass_clearance(path) or CLEARANCE
    own = net_clearance_map_by_id(path, {i: n.name for i, n in pcb.nets.items()})
    return behind(pcb, lambda a, b: max(base, own.get(a, 0.0), own.get(b, 0.0)))


def put_first(path: str) -> int:
    """Give the tracks and vias of the board file PATH that are `behind` a uuid
    that is not, wherever the file names them (a group lists its members by
    uuid). Their number."""
    if not path or not os.path.exists(path):
        return 0
    with open(path, encoding='utf-8', newline='') as fh:
        text = fh.read()
    if 'net_tie_pad_groups' not in text:
        return 0
    from kicad_parser import parse_kicad_pcb
    new = {item.uuid: uuid_before(first) for item, first in behind_on(parse_kicad_pcb(path), path) if item.uuid}
    if new:
        with open(path, 'w', encoding='utf-8', newline='') as fh:
            fh.write(re.sub('"(%s)"' % '|'.join(map(re.escape, new)), lambda m: f'"{new[m.group(1)]}"', text))
        print(f"  {len(new)} track(s) and via(s) at net ties given a uuid that sorts before the pad's (KiCad asks for the tie in that order only)")
    return len(new)
