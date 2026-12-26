"""A PAIR THE LANES LEFT OPEN LAID AS A PAIR: the chain's pair router (route_diff.py) asked for it on the board as it stands, before route.py takes the
nets left open one at a time (route_bus._router_step). route.py lays a net, not two side by side: given a pair's two legs it laid one along the surface
and the other through an inner layer.

route_diff.py knows a pair by the ends of its two names. One that the board's project declares by a net class carries its P and its N inside them
(pairs.declared): it goes by two names of its own while it is laid, in the board's file and its project alike, its net class with it"""
import contextlib
import io
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

SIBLINGS = ('.kicad_pcb', '.kicad_pro', '.kicad_dru')
#: what a pair laid coupled is in none of: the summary's lists of those laid otherwise (route_diff.py --json-out)
OTHERWISE = ('failed_diff_pairs', 'partial_diff_pairs', 'member_incomplete_pairs', 'uncoupled_diff_pairs', 'single_ended_diff_pairs')


def quoted(name):
    return '"' + name.replace('\\', '\\\\').replace('"', '\\"') + '"'


def alias(p, n, taken):
    """{net: the name it goes by} of the pair P, N (full names) where route_diff.py reads no pair in the two, else {}; none that begins a name of `taken`"""
    from net_queries import extract_diff_pair_base
    a, b = extract_diff_pair_base(p), extract_diff_pair_base(n)
    if a and b and (a[0], a[2]) == (b[0], b[2]) and a[1] and not b[1]:
        return {}
    k = next(k for k in range(len(taken) + 1) if not any(x.startswith(f'LEFT_OPEN_{k}') for x in taken))
    return {p: f'LEFT_OPEN_{k}_P', n: f'LEFT_OPEN_{k}_N'}


def swapped(path, named):
    """each file of the board PATH as `named(text)` gives it"""
    for ext in SIBLINGS:
        f = os.path.splitext(path)[0] + ext
        if os.path.isfile(f):
            txt = named(open(f, encoding='utf-8').read())
            with open(f, 'w', encoding='utf-8') as fh:
                fh.write(txt)


def patterns(path, rows=None):
    """the net class patterns of the project of the board PATH -- set to `rows` where given"""
    pro = os.path.splitext(path)[0] + '.kicad_pro'
    if not os.path.isfile(pro):
        return []
    doc = json.load(open(pro, encoding='utf-8'))
    net = doc.setdefault('net_settings', {})
    was = net.get('netclass_patterns') or []
    if rows is not None and rows != was:
        net['netclass_patterns'] = rows
        with open(pro, 'w', encoding='utf-8') as fh:
            json.dump(doc, fh, indent=2)
    return was


def renamed(path, names, inp):
    """the board PATH, a copy of INP, with each net of `names` {old: new} under its new name in all its files, in its net class still where that is given by a
    pattern the new name is none of"""
    from list_nets import read_design_rules, resolve_net_class

    def named(txt):
        for old, new in names.items():
            txt = txt.replace(quoted(old), quoted(new))
        return txt
    swapped(path, named)
    had, has = read_design_rules(inp), read_design_rules(path)
    more = [{'netclass': resolve_net_class(old, had), 'pattern': new} for old, new in names.items()]
    more = [r for r in more if resolve_net_class(r['pattern'], has) != r['netclass']]
    if more:
        patterns(path, more + patterns(path))


def back(path, names, inp):
    """...and back: OLD wherever NEW stands, the patterns INP's own"""
    def named(txt):
        for old, new in names.items():
            txt = txt.replace(new, quoted(old)[1:-1])
        return txt
    swapped(path, named)
    patterns(path, patterns(inp))


def lay(inp, out, p, n, args, sizes, work, tag, run, taken):
    """the pair P, N (full names) laid coupled by route_diff.py from the board INP to OUT, nothing else's copper taken up, at the first of `sizes` [(a leg's width,
    the gap between the two)] it completes at: which, or None (no OUT). `args`: route.py's arguments for the step (route_bus.router_args), its width aside;
    `run(argv, log)`: a tool of py_router run; `taken`: the board's net names"""
    from copy_board import copy_board
    names = alias(p, n, taken)
    src = os.path.join(work, f'{tag}_in.kicad_pcb')
    with contextlib.redirect_stdout(io.StringIO()):
        copy_board(inp, src)
        if names:
            renamed(src, names, inp)
    i = args.index('--track-width') if '--track-width' in args else None
    rest = list(args) if i is None else args[:i] + args[i + 2:]
    for width, gap in sizes:
        js = os.path.join(work, f'{tag}.json')
        for f in (js, out):
            if os.path.isfile(f):
                os.remove(f)
        run(['route_diff.py', src, out, '--nets', names.get(p, p), names.get(n, n), '--track-width', f'{width:g}', '--diff-pair-gap', f'{gap:g}', *rest,
             '--max-ripup', '0', '--no-gnd-vias', '--json-out', js], os.path.join(work, f'{tag}.log'))
        try:
            doc = json.load(open(js))
        except (OSError, ValueError):
            continue
        if os.path.isfile(out) and doc.get('routed_diff_pairs') and not any(doc.get(k) for k in OTHERWISE):
            if names:
                back(out, names, inp)
            return width, gap
    for ext in SIBLINGS + ('.kicad_prl',):
        with contextlib.suppress(OSError):
            os.remove(os.path.splitext(out)[0] + ext)
    return None
