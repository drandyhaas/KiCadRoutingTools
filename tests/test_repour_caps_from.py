#!/usr/bin/env python3
"""route_bus --caps-from (negotiated_buses._caps_serve): when the captures an earlier ends-only run made serve this one.

  python3 tests/test_repour_caps_from.py

autoroute's repour after the bus step's ends pours the planes again on the board it started from and finds the ends
again there; the captures the round before made are taken (route_bus --caps-from) where they are the ones this run
would make. A capture reads the pours in one place alone -- which routing layers carry a plane
(route_layers.plane_kinds) -- so they serve only where:

1. the board differs from the one they were made on in its pours alone: served, each capture copied, the earlier
   run's paths in its settings turned into this run's, the rest of it as it was;
2. a rule area (a keepout zone) is no pour: one added -- not served;
3. any other block differs (a track): not served;
4. a layer's plane kind differs (its pour moved to another layer): not served;
5. the settings this run's capture would run under differ (its sizes): not served;
6. no record of the board they were made on, or a bus's capture missing: not served.
The captures here are stand-ins (a pickled dict of settings and state): _caps_serve reads nothing else of them.
"""
import os
import pickle
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

from synth import RoutingBoard               # noqa: E402
import negotiated_buses as nb                # noqa: E402

LAYERS = ('F.Cu', 'In1.Cu', 'In2.Cu', 'B.Cu')     # (the synthetic board's own stack)
INNER = LAYERS[1:3]


def zone(net, layer, x0, y0, x1, y1, keepout=False):
    """a pour of `net` on `layer` over the box -- or (`keepout`) a rule area, no net"""
    head = '(zone (net 0) (net_name "")' if keepout else f'(zone (net "{net}")'
    rule = ('\n    (keepout (tracks not_allowed) (vias not_allowed) (pads allowed) (copperpour not_allowed) '
            '(footprints allowed))') if keepout else ''
    return (f'  {head} (layer "{layer}") (uuid "z-{layer}-{x0}-{y0}")\n'
            f'    (hatch edge 0.5) (connect_pads yes (clearance 0.2)) (min_thickness 0.1){rule}\n'
            f'    (fill yes (thermal_gap 0.5) (thermal_bridge_width 0.5) (island_removal_mode 0))\n'
            f'    (polygon (pts (xy {x0} {y0}) (xy {x1} {y0}) (xy {x1} {y1}) (xy {x0} {y1}))))\n')


def board(path, zones, track=False):
    """the same parts and copper every time, the zones `zones`; `track`: one track more"""
    b = RoutingBoard(w=40, h=30, layers=LAYERS)
    b.net('NA')
    b.net('NB')
    for i, x in enumerate((5, 10, 15)):
        b.pad('R%d' % i, x, 8, 'NB')
    b.pad('G1', 20, 15, 'NA')
    b.seg(5, 8, 10, 8, 'NB', w=0.2)
    if track:
        b.seg(10, 8, 15, 8, 'NB', w=0.2)
    t = b.text().rstrip()
    assert t.endswith(')')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(t[:-1] + ''.join(zones) + ')\n')
    return path


def main():
    tmp = tempfile.mkdtemp(prefix='caps_from_')
    old_root = os.path.join(tmp, 'step01_bus_ends_0.bus')
    old_caps = os.path.join(old_root, 'U1-X.ends.bus', 'caps')
    os.makedirs(old_caps)
    os.makedirs(os.path.join(old_root, 'U1-X.ends.bus', 'group'))
    base = [zone('NA', INNER[0], 0, 0, 40, 30), zone('NB', INNER[1], 2, 6, 18, 10)]
    made_on = board(os.path.join(tmp, 'made_on.kicad_pcb'), base)
    with open(os.path.join(old_caps, nb.CAPS_BOARD), 'w') as fh:
        fh.write('{"board": "%s"}' % made_on)
    env = {'AWX_RULES': 'clearance=0.1 track=0.1', 'BUS_EVENTS': os.path.join(old_root, 'events.jsonl'),
           'ENDS_CAPTURE': old_caps}
    state = {'menus': [1, 2, 3]}
    with open(os.path.join(old_caps, 'X.ends.pkl'), 'wb') as fh:
        pickle.dump({'st': state, 'env': env}, fh)
    group = os.path.join(old_root, 'U1-X.ends.bus', 'group')
    bad, n = [], [0]

    def ask(name, brd, env_over=None, buses=(('U1', 'X'),)):
        """_caps_serve of the captures above for board `brd` -- into a fresh run's captures' directory"""
        n[0] += 1
        new_root = os.path.join(tmp, f'step{n[0] + 1:02d}_bus_ends_{n[0]}.bus')
        caps = os.path.join(new_root, 'U1-X.ends.bus', 'caps')
        os.makedirs(caps)
        env_new = {k: v.replace(old_root, new_root) for k, v in env.items()}
        env_new.update(env_over or {})
        said = []
        got = nb._caps_serve(group, brd, list(buses), caps, env_new, said.append)
        return got, caps, new_root, said

    # 1. the pours alone moved: served, the paths turned into this run's
    got, caps, new_root, said = ask('pours', board(os.path.join(tmp, 'pours.kicad_pcb'),
                                                   [zone('NA', INNER[0], 0, 0, 40, 30),
                                                    zone('NB', INNER[1], 3, 6, 18, 11)]))
    if not got:
        bad.append(f'1. a board differing in its pours alone was not served: {said}')
    else:
        with open(os.path.join(caps, 'X.ends.pkl'), 'rb') as fh:
            cap = pickle.load(fh)
        if cap['st'] != state:
            bad.append('1. the capture served is not the one made')
        if cap['env']['BUS_EVENTS'] != os.path.join(new_root, 'events.jsonl') or \
                cap['env']['ENDS_CAPTURE'] != caps:
            bad.append(f'1. the paths in its settings were not turned into this run\'s: {cap["env"]}')
    # 2. a rule area added
    got, *_r, said = ask('keepout', board(os.path.join(tmp, 'keepout.kicad_pcb'),
                                          base + [zone('', INNER[1], 30, 20, 35, 25, keepout=True)]))
    if got:
        bad.append('2. a board with a rule area more was served')
    # 3. a track more
    got, *_r, said = ask('track', board(os.path.join(tmp, 'track.kicad_pcb'), base, track=True))
    if got:
        bad.append('3. a board with a track more was served')
    # 4. the plane on another layer
    got, *_r, said = ask('kinds', board(os.path.join(tmp, 'kinds.kicad_pcb'),
                                        [zone('NA', INNER[1], 0, 0, 40, 30), zone('NB', INNER[0], 2, 6, 18, 10)]))
    if got or not any('plane kind' in s for s in said):
        bad.append(f'4. a board whose plane moved to another layer was served, or not for its plane kinds: {said}')
    # 5. other sizes
    got, *_r, said = ask('settings', board(os.path.join(tmp, 'settings.kicad_pcb'), base),
                         {'AWX_RULES': 'clearance=0.09 track=0.1'})
    if got or not any('other settings' in s for s in said):
        bad.append(f'5. captures made at other sizes were served: {said}')
    # 6. a bus with no capture; no record of the board
    got, *_r, said = ask('bus', board(os.path.join(tmp, 'bus.kicad_pcb'), base), buses=(('U1', 'X'), ('U1', 'Y')))
    if got:
        bad.append('6. a group with a bus the earlier run captured not was served')
    os.remove(os.path.join(old_caps, nb.CAPS_BOARD))
    got, *_r, said = ask('record', board(os.path.join(tmp, 'record.kicad_pcb'), base))
    if got:
        bad.append('6. captures with no record of their board were served')
    shutil.rmtree(tmp, ignore_errors=True)
    for b_ in bad:
        print('FAIL:', b_)
    print('test_repour_caps_from:', 'FAIL' if bad else 'PASS')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
