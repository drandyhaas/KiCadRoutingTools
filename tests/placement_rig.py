"""A compiled placement (`grid_router.Placement`) made by hand, for tests of its
terms: parts as boxes with pads, no board file. `compiled.Compiled` is what
fills these dicts for a real board."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for _p in ('py_placer', 'py_router'):
    sys.path.insert(0, os.path.join(ROOT, _p))

from placement.simple import grid_router  # noqa: E402


def _turned(q, k):
    """A box turned by `k` quarter turns about the origin, the board's way."""
    for _ in range(k):
        q = (q[1], -q[2], q[3], -q[0])
    return tuple(v + 0.0 for v in q)


def part(rect, pads=(), **over):
    """A movable part on the front: its courtyard `rect` and its `pads`,
    [(x, y, net)], each 0.4 mm square, as offsets from its origin. `tab` adds
    to each of its four turns a {name: function of the turn 0..3}."""
    extra = over.pop('tab', {})
    tabs = []
    for k in range(4):
        box = _turned(rect, k)
        at = [_turned((x, y, x, y), k)[:2] for x, y, _n in pads]
        sq = [(x - 0.2, y - 0.2, x + 0.2, y + 0.2) for x, y in at]
        tab = {'turn': k, 'rect': box, 'boxes': [], 'grade': box, 'far': [], 'padbox': None,
               'pads': at, 'copper': sq, 'rows': sq, 'uses': sq, 'fronts': [(0.0, 0.0, 0.0)] * 4,
               'facing': [0] * len(pads), 'holes': [], 'pins': [], 'court': [], 'cover': None,
               'roof': [], 'solid': None, 'barred': [], 'lands': [], 'copper_box': None}
        tab.update({name: read(k) for name, read in extra.items()})
        tabs.append(tab)
    return {'side': 0, 'sides': 1, 'faces': 1, 'locked': False, 'movable': True, 'seated': False,
            'container': False, 'fence': False, 'far': False, 'drilled': False, 'wide': False,
            'pad_net': [n for _x, _y, n in pads], 'pad_weight': [1] * len(pads),
            'pad_layers': [1] * len(pads), 'deep': 0.0, 'intent': [], 'rings': [], 'open': 1, 'probe': False,
            'tabs': tabs, **over}


def placement(parts, poses, nets=0, board=(0.0, 0.0, 40.0, 40.0), **over):
    """The placement of `parts` at `poses` [(x, y, degrees)] on a `board` with
    `nets` signal nets of weight 1; `over` replaces entries of the spec."""
    spec = {'parts': parts, 'turns': [0.0, 90.0, 180.0, 270.0], 'clearance': 0.2, 'seat_gap': 0.01,
            'least': 2e-3, 'hard': 1.0, 'small': 4, 'inner': board,
            'centre': ((board[0] + board[2]) / 2, (board[1] + board[3]) / 2),
            'nets': [(1.0, True, False, True)] * nets if isinstance(nets, int) else nets, 'groups': [], 'hints': [], 'claims': [],
            'clusters': [], 'templates': [], 'shapes': [], 'limits': [], 'limit_reach': 0.0, 'keep': [],
            'fine': [], 'touching': [], 'weights': (2.0, 2.0, 1.0, 10.0, 2.0, 10.0, 5.0, 100.0, 500.0, 10.0, 0.0),
            'grid': (board[0], board[1], 0.5, int((board[2] - board[0]) * 2), int((board[3] - board[1]) * 2),
                     0.33, 2), 'gate': None, 'areas': [], 'near': 0.0, 'frames': [], **over}
    from placement.simple_anneal import rules
    nums = rules()
    nums['weights'] = list(nums['weights'].values())
    moves = {'movable': [i for i, p in enumerate(parts) if p['movable']], 'groups': [], 'free': [],
             'twins': [[] for _ in parts], 'alike': [], 'seats': [], **nums}
    return grid_router.Placement(spec, moves, list(poses))
