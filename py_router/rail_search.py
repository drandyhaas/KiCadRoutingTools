#!/usr/bin/env python3
"""THE SEARCH FOR EACH RAIL'S LAYER (autoroute.spread_pours; rail_layers has the price), in a process of its own.

    python3 rail_search.py BOARD ASK.json ANSWER.json

A layering is poured to be priced, and a pour as a step of the chain reads the board twice, writes it and cleans it up:
two thirds of its time, for a board thrown away. Here the pour tool's engine (route_planes.create_plane) pours in memory
what its own command line would pour (the sizes and margins it resolves from the board are asked of it: _asked): the
grounds first, whose via arrays every other pour goes round, then a layer at a time, each layer with its rails poured
once however many layerings share it. A move from one layering to the next changes two layers.

ASK holds the rails, the dominant one, the layers and the plan's sizes (RailLayers' arguments), the grounds' pours and
the pour tool's arguments. ANSWER: the layering kept, the layers given over to the rails, its price and what was tried.
The chain then pours the layering kept, once, by its ordinary step."""
import argparse
import contextlib
import copy
import io
import json
import os
import sys

KRT_TOOL = {'scope': [], 'kind': 'instrument'}   # #937: autoroute's own search; it reads a board and writes none

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)


def search(model, pour):
    """The layering of MODEL's rails (a RailLayers) that costs least: the one it proposes, then a rail at a time on
    another layer where that could pay, kept where the price of the whole falls, until none does. POUR(on, whole)
    gives the zones of layering ON ({rail: layer}) with the layers WHOLE given over, or None. Returns {'on', 'whole',
    'price' (a Price), 'said' [str], 'tried'}, or None where the first layering cannot be poured"""
    seen, said = {}, []

    def priced(on):
        key = tuple(sorted(on.items()))
        if key not in seen:
            whole = model.whole(on)
            zones = pour(on, whole)
            seen[key] = (model.price(zones, whole) if zones is not None else None, whole)
        return seen[key]

    def named(on):
        given = model.whole(on)
        off = ', '.join(f'{n} on {l}' for n, l in on.items() if l != model.rail_layer)
        return (off or f'every rail on {model.rail_layer}') \
            + (f" ({', '.join(given)} given over to the rails)" if given else '')
    on = model.propose()
    price, whole = priced(on)
    if price is None:
        return None
    said.append(f'proposed {named(on)}: {price.said(model.worth)}')
    while True:
        for n, l in model.moves(on, price):
            cand = dict(on, **{n: l})
            if tuple(sorted(cand.items())) in seen:
                continue
            its, given = priced(cand)
            kept = its is not None and its.beats(price)
            said.append(f'{n} on {l}: ' + (its.said(model.worth) if its else 'no pour came out')
                        + ('; kept' if kept else ''))
            if kept:
                on, price, whole = cand, its, given
                break
        else:
            return dict(on=on, whole=whole, price=price, said=said, named=named(on), tried=len(seen))


def _asked(argv):
    """the arguments route_planes' command line ARGV hands its engine, resolved from the board as it resolves them"""
    import route_planes

    class Asked(Exception):
        pass
    got = {}

    def engine(**kwargs):
        got.update(kwargs)
        raise Asked
    real, was = route_planes.create_plane, sys.argv
    route_planes.create_plane, sys.argv = engine, ['route_planes.py', *argv]
    try:
        route_planes.main()
    except Asked:
        pass
    finally:
        route_planes.create_plane, sys.argv = real, was
    return got


class Pours:
    """the pours of a board, in memory: `pour(on, whole)` for search()"""

    def __init__(self, board, pcb, rails, grounds, rail_layer, arguments):
        self.rail_layer, self.board, self.order = rail_layer, board, list(rails)
        self.kept = {}
        pairs = [tuple(p) for p in grounds]
        layers = list(dict.fromkeys(l for _n, l in pairs)) + [rail_layer]
        self.asked = _asked([board, os.path.join(os.path.dirname(board), 'none.kicad_pcb'), '--nets', *[n for n, _l in pairs],
                             *rails, '--plane-layers', *[l for _n, l in pairs], *[rail_layer] * len(rails), *arguments])
        self.bare = copy.deepcopy(pcb)
        self.ground_zones = self._poured(pairs, (), self.bare) if pairs else []
        self.layers = layers

    def _poured(self, pairs, local, pcb):
        """the zones of PAIRS [(net, layer)] poured on PCB, which takes the vias laid with them"""
        from kicad_parser import Zone
        from route_planes import create_plane
        on = {}
        for n, l in pairs:
            on.setdefault(l, []).append(n)
        copper = [l for l in pcb.board_info.copper_layers if l in on]
        said = create_plane(**dict(self.asked, input_file=self.board, output_file='', net_names=[n for n, _l in pairs],
                                   plane_layers=[l for _n, l in pairs], layer_nets=on, local_layers=list(local),
                                   all_layers=[pcb.board_info.copper_layers[0], *copper, pcb.board_info.copper_layers[-1]],
                                   pcb_data=pcb, dry_run=True, return_results=True))
        return [Zone(net_id=z['net_id'], net_name=z['net_name'], layer=z['layer'],
                     polygon=[tuple(q) for q in z['polygon_points']], priority=z.get('priority') or 0,
                     clearance=z['clearance'], min_thickness=z['min_thickness'])
                for z in said[5] if not z.get('keepout')]

    def pour(self, on, whole):
        zones = list(self.ground_zones)
        for layer in dict.fromkeys(on.values()):
            nets = tuple(n for n in self.order if on[n] == layer)
            local = layer != self.rail_layer and layer not in whole
            key = (layer, nets, local)
            if key not in self.kept:
                self.kept[key] = self._poured([(n, layer) for n in nets], [layer] if local else [],
                                              copy.deepcopy(self.bare))
            if not self.kept[key]:
                return None
            zones += self.kept[key]
        return zones


def main():
    from kicad_parser import parse_kicad_pcb
    from rail_layers import RailLayers
    ap = argparse.ArgumentParser(description="Each rail's layer on a board's planes: the search autoroute's planes step "
                                             "runs. Reads the board, writes the answer, no board.")
    ap.add_argument('board', help='the board the planes are poured from')
    ap.add_argument('ask', help='JSON: the rails, the layers and the sizes (autoroute.spread_pours)')
    ap.add_argument('answer', help='JSON written: the layering that costs least, and its price')
    args = ap.parse_args()
    board, answer = args.board, args.answer
    with open(args.ask, encoding='utf-8') as f:
        a = json.load(f)
    pcb = parse_kicad_pcb(board)
    model = RailLayers(pcb, a['census'], a['rails'], a['background'], a['rail_layer'], a['spares'], a['planes'],
                       a['track'], a['clearance'], a['via'], a['array_vias'])
    pours = Pours(board, pcb, model.rails, a['grounds'], a['rail_layer'], a['arguments'])

    def quiet(on, whole):
        print('POUR', {n: l for n, l in on.items() if l != a['rail_layer']}, 'given over', list(whole), flush=True)
        said = io.StringIO()
        try:
            with contextlib.redirect_stdout(said):
                return pours.pour(on, whole)
        except Exception:                                      # noqa: BLE001
            print(said.getvalue()[-4000:])
            raise
    got = search(model, quiet)
    if got is not None:
        p, v = got['price'], model.worth
        got['price'] = dict(total=p.total / v, joins=p.joins / v, lanes=p.lanes / v, walls=p.walls / v,
                            cut={l: len(c) for l, c in p.cut.items()},
                            apart={n: [of - held, of, pays / v] for n, (pays, held, of, _k) in p.nets.items() if held < of})
        got['pours'] = len(pours.kept)
        for line in got['said']:
            print(line)
    with open(answer, 'w', encoding='utf-8') as f:
        json.dump(got, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
