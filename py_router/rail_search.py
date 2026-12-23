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
    """The layering of MODEL's rails (a RailLayers) that costs least. From the plan's own rails up: the others that stand
    in nobody's way poured with them, then the contested ones, those tracks would cost most first, each kept where the
    price of the whole falls and left to tracks where it does not; at last a rail at a time on another layer, or off
    again, where that pays. Where a rail comes out apart from its source, the same is poured once more with the
    background's sheet giving way to it. POUR(on, whole, yields) gives the zones of layering ON ({rail: layer, None for
    tracks}) with the layers WHOLE given over and the sheet yielding to the rails YIELDS, or None. Returns {'on',
    'whole', 'yields', 'price' (a Price), 'said' [str], 'tried'}, or None where the plan's own cannot be poured"""
    seen, said = {}, []

    def priced(on, yields):
        key = (_key(on), yields)
        if key not in seen:
            whole = model.whole(on)
            zones = pour(on, whole, yields)
            seen[key] = (model.price(zones, whole) if zones is not None else None, whole)
        return seen[key]

    def named(on, yields):
        given = model.whole(on)
        off = ', '.join(f'{n} on {l}' if l else f'{n} left to tracks' for n, l in on.items() if l != model.rail_layer)
        return (off or f'every rail on {model.rail_layer}') \
            + (f" ({', '.join(given)} given over to the rails)" if given else '') \
            + (f" (the sheet giving way to {', '.join(yields)})" if yields else '')

    def best(on, yields):
        """(price, layers given over, yields) of layering ON, the sheet giving way where that is the cheaper"""
        its, whole = priced(on, yields)
        more = tuple(n for n in model.rails if n in yields or (its is not None and n in model.cut_off(on, its)))
        if more != yields:
            other = priced(on, more)
            if other[0] is not None and other[0].beats(its):
                return (*other, more)
        return its, whole, yields

    def step(state, what, on):
        """the layering ON where it is cheaper than STATE's, else STATE, and whether it moved"""
        if any(k == _key(on) for k, _y in seen):
            return state, False
        its = best(on, state[3])
        kept = its[0] is not None and its[0].beats(state[1])
        said.append(f'{what}: ' + (its[0].said(model.worth) if its[0] else 'no pour came out')
                    + (f", the sheet giving way to {', '.join(its[2])}" if its[2] != state[3] else '')
                    + ('; kept' if kept else ''))
        return ((on, *its), True) if kept else (state, False)
    likely = model.propose()
    contested = [n for n in likely if n not in model.fixed and model.contested(n)]
    on = {n: None if n in contested else l for n, l in likely.items()}
    price, whole, yields = best(on, ())
    if price is None:
        return None
    said.append(f'poured first {named(on, yields)}: {price.said(model.worth)}')
    state = (on, price, whole, yields)
    for n in sorted(contested, key=lambda n: model.taps(n) - model.tracks(n)):
        state, _moved = step(state, f'{n} on {likely[n]}', dict(state[0], **{n: likely[n]}))
    while True:
        for n, l in model.moves(state[0], state[1]):
            state, moved = step(state, f'{n} on {l}' if l else f'{n} left to tracks', dict(state[0], **{n: l}))
            if moved:
                break
        else:
            on, price, whole, yields = state
            return dict(on=on, whole=whole, yields=list(yields), price=price, said=said, named=named(on, yields),
                        tried=len(seen))


def _key(on):
    return tuple(sorted((n, l or '') for n, l in on.items()))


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
    """the pours of a board, in memory: `pour(on, whole, yields)` for search()"""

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

    def _poured(self, pairs, local, pcb, yields=()):
        """the zones of PAIRS [(net, layer)] poured on PCB, which takes the vias laid with them, the sheet yielding to
        YIELDS"""
        import fab_notes
        from kicad_parser import Zone
        from route_planes import create_plane
        on = {}
        for n, l in pairs:
            on.setdefault(l, []).append(n)
        copper = [l for l in pcb.board_info.copper_layers if l in on]
        # (which vias stand in solder paste is a shipped board's matter, and a third of a pour's time)
        real, fab_notes.via_paste_sites = fab_notes.via_paste_sites, lambda *_a, **_k: []
        try:
            said = create_plane(**dict(self.asked, input_file=self.board, output_file='', net_names=[n for n, _l in pairs],
                                       plane_layers=[l for _n, l in pairs], layer_nets=on, local_layers=list(local),
                                       sheet_yields=list(yields),
                                       all_layers=[pcb.board_info.copper_layers[0], *copper, pcb.board_info.copper_layers[-1]],
                                       pcb_data=pcb, dry_run=True, return_results=True))
        finally:
            fab_notes.via_paste_sites = real
        return [Zone(net_id=z['net_id'], net_name=z['net_name'], layer=z['layer'],
                     polygon=[tuple(q) for q in z['polygon_points']], priority=z.get('priority') or 0,
                     clearance=z['clearance'], min_thickness=z['min_thickness'])
                for z in said[5] if not z.get('keepout')]

    def pour(self, on, whole, yields=()):
        zones = list(self.ground_zones)
        for layer in dict.fromkeys(l for l in on.values() if l):
            nets = tuple(n for n in self.order if on[n] == layer)
            local = layer != self.rail_layer and layer not in whole
            its = tuple(n for n in yields if n in nets)
            key = (layer, nets, local, its)
            if key not in self.kept:
                self.kept[key] = self._poured([(n, layer) for n in nets], [layer] if local else [],
                                              copy.deepcopy(self.bare), its)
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
                       a['track'], a['clearance'], a['via'], a['array_vias'], a['drill'], a['fixed'], a['widths'])
    pours = Pours(board, pcb, model.rails, a['grounds'], a['rail_layer'], a['arguments'])

    def quiet(on, whole, yields):
        print('POUR', {n: l for n, l in on.items() if l != a['rail_layer']}, 'given over', list(whole), 'the sheet yields to',
              list(yields), flush=True)
        said = io.StringIO()
        try:
            with contextlib.redirect_stdout(said):
                return pours.pour(on, whole, yields)
        except Exception:                                      # noqa: BLE001
            print(said.getvalue()[-4000:])
            raise
    got = search(model, quiet)
    if got is not None:
        p, v = got['price'], model.worth
        got['price'] = dict(total=p.total / v, joins=p.joins / v, taps=p.taps / v, tracks=p.tracks / v,
                            lanes=p.lanes / v, walls=p.walls / v,
                            cut={l: len(c) for l, c in p.cut.items()},
                            apart={n: [of - held, of, pays / v] for n, (pays, held, of, k) in p.nets.items() if k and held < of},
                            left={n: [model.tracks(n) / v] for n, l in got['on'].items() if not l})
        got['sources'] = {n: repr(model.sources[n]) for n in model.rails if n in model.sources}
        got['pours'] = len(pours.kept)
        for line in got['said']:
            print(line)
    with open(answer, 'w', encoding='utf-8') as f:
        json.dump(got, f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
