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


def test_other_nets_change_key():
    """a keep-out's nets are a frozen set, told by identity: another set is seen, and one of the same names is the same key"""
    cfg = _config()
    key = ppt._config_key(cfg)
    cfg.rules.net_keepouts[0]['nets'] = frozenset({'SIG', 'CLK'})
    key2 = ppt._config_key(cfg)
    assert key2 != key
    for k in range(200):            # (sets that come and go, so that one takes the place in memory another had)
        cfg.rules.net_keepouts[0]['nets'] = frozenset({'SIG', f'N{k}'})
        assert ppt._config_key(cfg) not in (key, key2)
    cfg.rules.net_keepouts[0]['nets'] = frozenset({'SIG'})
    assert ppt._config_key(cfg) == key


def test_key_holds_no_list():
    """hundreds of keep-outs that name hundreds of nets each: the key is no longer for them"""
    cfg = _config()
    few = len(repr(ppt._config_key(cfg)))
    one = cfg.rules.net_keepouts[0]
    cfg.rules.net_keepouts = [dict(one, name=f'K{k}', nets=frozenset(f'N{k * n}' for n in range(300))) for k in range(300)]
    assert len(repr(ppt._config_key(cfg))) < few + 200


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
