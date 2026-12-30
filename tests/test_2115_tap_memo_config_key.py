#!/usr/bin/env python3
"""The tap window-map memo keys config on plane_pad_tap._config_key, a cheap
stand-in for repr(config) (whose text is megabytes on boards with many rule-area
keep-outs). Two configs must get equal keys exactly when their reprs are equal:

  1. equal configs (fresh copies, equal keep-out lists) -> equal keys;
  2. any config field, a rules field, or the keep-out list content differing
     -> different keys, as repr differs;
  3. 0.0 vs -0.0 stays apart (repr tells them apart, == does not);
  4. a rebound keep-out list with new content is seen at once;
  5. a non-GridRouteConfig falls back to repr;
  6. every repr field of GridRouteConfig and of DesignRules reaches the key;
  7. a keep-out list edited in place (appended to, or a nested value changed)
     is seen at once.

    python3 tests/test_2115_tap_memo_config_key.py
"""
import copy
import dataclasses
import os
import sys
from dataclasses import replace

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

import plane_pad_tap as ppt  # noqa: E402
from design_rules import DesignRules  # noqa: E402
from routing_config import GridRouteConfig  # noqa: E402

FAILS = []


def check(name, cond, detail=''):
    print(("  ok   " if cond else "  FAIL ") + name + (f"  {detail}" if detail else ''))
    if not cond:
        FAILS.append(name)


def keepouts(n, shift=0.0):
    return [{'net_ids': frozenset({i % 7}), 'layer': 'In1.Cu',
             'poly': [(i + shift, 0.0), (i + 1.0, 0.0), (i + 1.0, 1.0)]}
            for i in range(n)]


def make(**kw):
    rules = DesignRules(net_names={1: 'GND', 2: 'VCC'})
    rules.net_keepouts = keepouts(50)
    cfg = GridRouteConfig(rules=rules, net_clearances={1: 0.2})
    return replace(cfg, **kw) if kw else cfg


def agree(a, b):
    """Key equality must match repr equality."""
    return (ppt._config_key(a) == ppt._config_key(b)) == (repr(a) == repr(b))


def perturbed(v):
    """A value of the same kind as v whose repr differs."""
    if isinstance(v, bool):
        return not v
    if isinstance(v, int):
        return v + 1
    if isinstance(v, float):
        return v + 0.125
    if isinstance(v, str):
        return v + 'x'
    if isinstance(v, dict):
        return {**v, 'zz': 1}
    if isinstance(v, list):
        return v + ['zz']
    if isinstance(v, tuple):
        return v + ('zz',)
    if isinstance(v, (set, frozenset)):
        return type(v)(v | {'zz'})
    if v is None:
        return 'zz'
    raise TypeError(f'no perturbation for {type(v).__name__}')


def with_field(cfg, owner, name):
    """A copy of cfg with one field of cfg (owner 'config') or of cfg.rules
    (owner 'rules') perturbed. Plain attribute writes: no __post_init__."""
    out = copy.copy(cfg)
    target = out
    if owner == 'rules':
        target = out.rules = copy.copy(cfg.rules)
    setattr(target, name, perturbed(getattr(target, name)))
    return out


def main():
    base = make()
    twin = make()
    check('equal configs, distinct objects: equal keys',
          ppt._config_key(base) == ppt._config_key(twin) and repr(base) == repr(twin))

    variants = {
        'clearance': replace(base, clearance=base.clearance + 0.01),
        'dict field': replace(base, net_clearances={1: 0.25}),
        'rules net_names': replace(base, rules=replace(base.rules, net_names={1: 'GND'})),
        'rules keepouts shifted': replace(base, rules=replace(
            base.rules, net_keepouts=keepouts(50, shift=0.001))),
        'rules keepouts shorter': replace(base, rules=replace(
            base.rules, net_keepouts=keepouts(49))),
        'neg zero': replace(base, clearance=-0.0),
        'pos zero': replace(base, clearance=0.0),
    }
    for name, v in variants.items():
        check(f'{name}: key differs iff repr differs', agree(base, v)
              and ppt._config_key(base) != ppt._config_key(v))
    check('0.0 vs -0.0 apart', ppt._config_key(variants['neg zero'])
          != ppt._config_key(variants['pos zero']))

    # A net's or a pair's own settings hold the run's (`run_config`): a change of the run's changes the key as it
    # changes the repr, and its keep-outs are not written out either (15 MB a key on a large board).
    own = [replace(base, track_width=0.3, run_config=c)
           for c in (base, twin, variants['clearance'], variants['rules keepouts shifted'], variants['rules keepouts shorter'])]
    check("the run's settings within a net's: a key for each content",
          all(agree(own[0], o) for o in own[1:]) and len({ppt._config_key(o) for o in own}) == 4)
    many = replace(base, rules=replace(base.rules, net_keepouts=keepouts(5000)))
    check('...and a short one', len(repr(ppt._config_key(replace(many, run_config=many)))) * 5 < len(repr(many)))

    # Every field repr shows must reach the key: one perturbed at a time.
    for owner, obj in (('config', base), ('rules', base.rules)):
        missed = []
        n = 0
        for f in dataclasses.fields(obj):
            if not f.repr or (owner == 'config' and f.name == 'rules'):
                continue
            n += 1
            v = with_field(base, owner, f.name)
            if repr(v) == repr(base) or ppt._config_key(v) == ppt._config_key(base):
                missed.append(f.name)
        check(f'every {owner} repr field changes the key ({n} fields)',
              n > 0 and not missed, ' '.join(missed))

    # The keep-out repr is memoised; rebinding to new content (what every
    # writer does) must change the key straight away.
    cfg = make()
    k1 = ppt._config_key(cfg)
    cfg.rules.net_keepouts = keepouts(50, shift=0.5)
    check('rebound keep-out list seen', ppt._config_key(cfg) != k1 and agree(make(), cfg))
    cfg.rules.net_keepouts = keepouts(50)
    check('rebound back to equal content: equal key', ppt._config_key(cfg) == k1)

    # ...and so must an edit of the same list object: an append (length
    # changes), a replaced element and a nested value (length does not).
    cfg = make()
    k0 = ppt._config_key(cfg)
    cfg.rules.net_keepouts.append(keepouts(1)[0])
    k_app = ppt._config_key(cfg)
    check('in-place append seen', k_app != k0 and agree(make(), cfg))
    cfg.rules.net_keepouts[0] = keepouts(1, shift=0.25)[0]
    k_rep = ppt._config_key(cfg)
    check('in-place element replace seen', k_rep != k_app)
    cfg.rules.net_keepouts[1]['poly'][0] = (9.0, 9.0)
    k_nest = ppt._config_key(cfg)
    check('nested in-place edit seen', k_nest != k_rep)
    twin = make()
    twin.rules.net_keepouts = copy.deepcopy(cfg.rules.net_keepouts)
    check('edited list keys as an equal fresh one', ppt._config_key(twin) == k_nest
          and repr(twin) == repr(cfg))

    class Other:
        def __repr__(self):
            return 'Other()'
    check('non-GridRouteConfig falls back to repr', ppt._config_key(Other()) == 'Other()')

    print('FAIL' if FAILS else 'PASS', len(FAILS))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
