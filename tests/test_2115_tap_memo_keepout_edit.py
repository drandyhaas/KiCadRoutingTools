"""The tap window-map memo's config key must follow a rule-area keep-out that
is edited in place: the list object and its length stay the same, the geometry
does not, so a key held per list object would serve a stale map."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'py_router'))

import plane_pad_tap as ppt  # noqa: E402
from design_rules import DesignRules  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402


def _config():
    cfg = GridRouteConfig(rules=DesignRules())
    cfg.rules.net_keepouts = [{
        'name': 'test', 'rule': 'test',
        'polygon': [(0., 0.), (1., 0.), (1., 1.)], 'holes': [],
        'layers': {'F.Cu'}, 'tracks_allowed': False, 'vias_allowed': False,
        'nets': frozenset({'SIG'})}]
    return cfg


def test_moved_polygon_point_changes_key():
    cfg = _config()
    key = ppt._config_key(cfg)
    cfg.rules.net_keepouts[0]['polygon'][0] = (2., 2.)
    assert ppt._config_key(cfg) != key


def test_changed_flag_and_layer_set_change_key():
    cfg = _config()
    key = ppt._config_key(cfg)
    cfg.rules.net_keepouts[0]['vias_allowed'] = True
    key2 = ppt._config_key(cfg)
    assert key2 != key
    cfg.rules.net_keepouts[0]['layers'].add('B.Cu')
    assert ppt._config_key(cfg) != key2


def test_edit_undone_restores_key():
    cfg = _config()
    key = ppt._config_key(cfg)
    cfg.rules.net_keepouts[0]['polygon'][0] = (2., 2.)
    ppt._config_key(cfg)
    cfg.rules.net_keepouts[0]['polygon'][0] = (0., 0.)
    assert ppt._config_key(cfg) == key


def test_unmarshallable_keepout_value_still_keys_on_content():
    cfg = _config()
    cfg.rules.net_keepouts[0]['extra'] = object
    key = ppt._config_key(cfg)
    cfg.rules.net_keepouts[0]['polygon'][0] = (2., 2.)
    assert ppt._config_key(cfg) != key


if __name__ == '__main__':
    for _name, _fn in sorted(globals().items()):
        if _name.startswith('test_') and callable(_fn):
            _fn()
            print(f"PASS: {_name}")
