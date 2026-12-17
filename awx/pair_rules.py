#!/usr/bin/env python3
"""THE BOARD'S RULES THAT SPACE TWO KINDS OF NETS APART, read for the bus step.

The step lays its copper at one clearance (rules.py). A board's rules file may ask more between two KINDS of nets --
a rule that keeps the tracks of one net class a larger distance off the tracks of the others -- and may lift that
again for tracks the board puts in a named KiCad group (`memberOfGroup()`): inside a fine-pitch ball field the larger
clearance cannot be held between two neighbouring balls' escapes at all, and the board's own rule says where it need
not be. Everything here is read by py_router's own resolver (design_rules.DesignRules, KiCad's precedence: the last
rule that matches wins), as the route step reads it -- never a second reader:

- `table`: the clearance between a track or via of one kind and a track or via of another, a symmetric table over
  the KINDS of the board's nets (nets no clearance rule tells apart are one kind), each entry the larger of the
  step's clearance and what a custom rule asks of that pair (a net class and a Board Setup minimum are the chain's
  sizes' to say: route_bus.net_rules). None where no pair is asked more than the step's clearance -- the step as it
  was, bit for bit.
- `escape_plan`: the group a rule names whose membership lowers the clearance of some pair the step lays and raises
  none (the name read off the rules file, never written in code; a name with a wildcard is not used, and is named),
  the item types it lifts, and each ball array's ESCAPE BOX: its balls' box grown by one pitch (the extent of the
  array's lattice, lattice_array.Array: its lines stand from the first ball less a pitch to the last ball and a
  pitch) and by the run two neighbouring lanes at the step's clearance need to step apart, at 45 degrees, to the
  largest clearance the group lifts -- that clearance less the lifted one. None where no rule names such a group.
- `stamp_text` / `stamp_file`: the step's package-escape tracks made members of that group -- every track of a net
  with a pad on an array lying in the array's escape box (a track with one end inside split at the box's edge, its
  inner piece the member), on any layer -- in ONE group block of the board's own file dialect, with a uuid derived
  from the group's name, rewritten from scratch each time (idempotent). An item already in another group is left
  there. Every check of the step reads the board with it (route_bus, whole_route, group_ends, negotiated_buses),
  and the board it hands on carries it; the gate is check_drc, which grades a grouped track with its groups.
"""
KRT_TOOL = {'scope': [], 'kind': 'utility'}   # #937: a research tool (awx), catalogued, shown at no door
import collections
import contextlib
import io
import itertools
import math
import os
import re
import sys
import uuid as _uuid

HERE = os.path.dirname(os.path.abspath(__file__))
if os.path.join(HERE, '..', 'py_router') not in sys.path:
    sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

#: the item type pairs a pair table holds: a track against a track, a track against a via, a via against a via
TYPES = (('track', 'track'), ('track', 'via'), ('via', 'via'))
_WILD = re.compile(r'[*?]')


def _dru(board):
    return os.path.splitext(board)[0] + '.kicad_dru'


def _quiet_rules(pcb, board):
    from design_rules import DesignRules
    with contextlib.redirect_stdout(io.StringIO()):
        return DesignRules.from_project(pcb, board)


def _layers(dr, pcb):
    """the copper layers a clearance rule is read on: each, where a rule's layer clause or condition names one; else
    none (one reading for every layer)"""
    if any('clearance' in r_.constraints and (r_.layer_clause or 'ayer' in (r_.condition_src or ''))
           for r_ in dr.rules):
        return list(pcb.board_info.copper_layers or ())
    return [None]


def _reps(dr, pcb):
    """{signature: [up to two net ids]} of every named net on the board -- the nets no rule can tell apart share one
    (route_bus._sig_nets: their classes, the literals their names match, a pair suffix)"""
    import route_bus as rb
    names = {i: n.name for i, n in pcb.nets.items() if i and n.name}
    return rb._sig_nets(dr, sorted(names), names), names


def _value(dr, custom, a, ta, b, tb, layers, groups_a=frozenset()):
    """the clearance a custom rule sets between an item `ta` of net `a` (in `groups_a`) and an item `tb` of net `b`,
    the largest over `layers`; (value, rule) or (None, None) where no custom rule sets it. `custom` None: whatever
    sets it -- a class's value, a Board Setup minimum -- (value or 0.0, its rule or None)"""
    best = (None, None)
    for L in layers:
        ia = dr.item_for_net(a, ta, L, **({'groups': frozenset(groups_a)} if groups_a else {}))
        c = dr.resolve_for_copper('clearance', ia, dr.item_for_net(b, tb, L), L)
        if custom is None:
            v_ = float(c.min or 0.0)
            if best[0] is None or v_ > best[0]:
                best = (v_, c.min_rule)
        elif c.min is not None and c.min_rule in custom and (best[0] is None or c.min > best[0]):
            best = (float(c.min), c.min_rule)
    return best


class PairTable:
    """The clearance between two kinds of nets' copper, per item type pair (TYPES): `kinds` {net name: kind index},
    `values` {'track/track': [[mm]]}, `rules` {'track/track': [[rule name or None]]}, `base` the step's clearance.
    `between(a, b, ta, tb)` the clearance between the copper of net names a and b: `base` for a name not listed (a
    net the board does not name)"""

    def __init__(self, kinds, values, rules, base):
        self.kinds, self.values, self.rules, self.base = kinds, values, rules, float(base)

    def kind(self, name):
        return self.kinds.get(name)

    def between(self, a, b, ta='track', tb='track'):
        ka, kb = self.kinds.get(a), self.kinds.get(b)
        if ka is None or kb is None:
            return self.base
        key = f'{ta}/{tb}' if f'{ta}/{tb}' in self.values else f'{tb}/{ta}'
        return self.values[key][ka][kb]

    def extra(self, a, b, ta='track', tb='track'):
        """what the pair asks over the step's clearance: 0.0 for every pair a rule asks no more of"""
        return self.between(a, b, ta, tb) - self.base

    def largest(self):
        return max(v for t in self.values.values() for row in t for v in row)

    def to_json(self):
        return {'base': self.base, 'kinds': self.kinds, 'values': self.values, 'rules': self.rules}

    @classmethod
    def from_json(cls, d):
        return cls(d['kinds'], d['values'], d['rules'], d['base'])

    def describe(self):
        """one line per kind pair a rule asks more of"""
        inv = collections.defaultdict(list)
        for n, k in sorted(self.kinds.items()):
            inv[k].append(n)
        out = []
        for key, t in self.values.items():
            for i, j in itertools.combinations_with_replacement(range(len(t)), 2):
                if t[i][j] > self.base + 1e-9:
                    out.append(f"{key} {len(inv[i])} net(s) like {inv[i][0]} against {len(inv[j])} like {inv[j][0]}:"
                               f" {t[i][j]:g} mm (rule '{self.rules[key][i][j]}')")
        return out


def table(board, pcb, base):
    """THE PAIR TABLE of `board` (parsed: `pcb`) at the step's clearance `base`, or None: no rules file, no custom
    clearance rule, or none that asks any pair of the board's nets' tracks and vias more than `base`"""
    if not os.path.isfile(_dru(board)):
        return None
    dr = _quiet_rules(pcb, board)
    custom = {r_.name for r_ in dr.rules if 'clearance' in r_.constraints}
    if not custom:
        return None
    sig, names = _reps(dr, pcb)
    layers = _layers(dr, pcb)
    reps = list(sig.values())
    n = len(reps)
    vals = {f'{ta}/{tb}': [[base] * n for _ in range(n)] for ta, tb in TYPES}
    why = {f'{ta}/{tb}': [[None] * n for _ in range(n)] for ta, tb in TYPES}
    raised = False
    for i, j in itertools.combinations_with_replacement(range(n), 2):
        a = reps[i][0]
        b = reps[j][1] if i == j and len(reps[j]) > 1 else (None if i == j else reps[j][0])
        if b is None:
            continue
        for ta, tb in TYPES:
            v, r_ = _value(dr, custom, a, ta, b, tb, layers)
            if ta != tb:
                v2, r2 = _value(dr, custom, b, ta, a, tb, layers)
                if v2 is not None and (v is None or v2 > v):
                    v, r_ = v2, r2
            if v is not None and v > base + 1e-9:
                raised = True
                key = f'{ta}/{tb}'
                vals[key][i][j] = vals[key][j][i] = round(v, 6)
                why[key][i][j] = why[key][j][i] = r_
    if not raised:
        return None
    # (the kinds: signatures whose rows are the same are one kind)
    row_of = [tuple(tuple(vals[k][i]) for k in vals) for i in range(n)]
    kind_of_row, kind_of_sig = {}, []
    for i in range(n):
        kind_of_sig.append(kind_of_row.setdefault(row_of[i], len(kind_of_row)))
    first = {}
    for i, k in enumerate(kind_of_sig):
        first.setdefault(k, i)
    kn = len(first)
    kvals = {k: [[vals[k][first[x]][first[y]] for y in range(kn)] for x in range(kn)] for k in vals}
    krules = {k: [[why[k][first[x]][first[y]] for y in range(kn)] for x in range(kn)] for k in why}
    # (every named net, by its signature's kind: route_bus._sig_nets' signature)
    from design_rules import match_dp_suffix, netname_matches
    lits = sorted({m_ for r_ in dr.rules for m_ in re.findall(r"'([^']*)'", r_.condition_src or '')})
    keys = list(sig.keys())
    kinds = {}
    for nid, nm in names.items():
        k_ = (dr.class_constituents(nid), frozenset(l_ for l_ in lits if netname_matches(nm, l_)),
              bool(match_dp_suffix(nm)[0]))
        kinds[nm] = kind_of_sig[keys.index(k_)]
    return PairTable(kinds, kvals, krules, base)


# ----------------------------------------------------------------------------------------------- the escape group

class EscapePlan:
    """the group a board's rule names whose membership lifts a clearance the step's copper needs (`group`, read off
    the rules file), the rule that lifts it (`rule`), the item types it lifts (`types`), the largest clearance it
    lifts and the one it lifts it to (`lifted`, `to`), and each ball array's escape box: `arrays` [(ref, (x0, y0,
    x1, y1), {net ids})]"""

    def __init__(self, group, rule, types, lifted, to, arrays, skipped=()):
        self.group, self.rule, self.types, self.lifted, self.to = group, rule, tuple(types), lifted, to
        self.arrays, self.skipped = arrays, tuple(skipped)

    @property
    def run(self):
        """the run two neighbouring lanes at the lifted-to clearance need to step apart at 45 degrees to the largest
        clearance the group lifts: that clearance less the lifted-to one"""
        return max(0.0, self.lifted - self.to)


def group_terms(node, out):
    """every group name a parsed condition's memberOfGroup() terms read, as written"""
    if isinstance(node, tuple) and node:
        if node[0] == 'call' and node[2] == 'memberofgroup' and node[3]:
            out.append(node[3][0])
        else:
            for c in node[1:]:
                group_terms(c, out)
    return out


def escape_plan(board, pcb, base=None):
    """THE ESCAPE GROUP of `board` (parsed: `pcb`), or None (see the module): the first group in the rules file's
    order whose membership, given to a track (or a via) of a net, lowers the clearance some pair of the board's nets'
    copper is asked and raises none past the step's own clearance `base` (the active rules')"""
    if base is None:
        import rules as _rules
        base = _rules.active().clearance
    if not os.path.isfile(_dru(board)):
        return None
    dr = _quiet_rules(pcb, board)
    names_ = []
    for r_ in dr.rules:
        if 'clearance' in r_.constraints and r_.condition is not None:
            for g in group_terms(r_.condition, []):
                if g not in names_:
                    names_.append(g)
    if not names_:
        return None
    custom = {r_.name for r_ in dr.rules if 'clearance' in r_.constraints}
    sig, _names = _reps(dr, pcb)
    layers = _layers(dr, pcb)
    reps = [n for ns in sig.values() for n in ns]
    skipped, got = [], None
    for g in names_:
        if _WILD.search(g):
            skipped.append(f"group '{g}': a pattern, not a name the step can write")
            continue
        lowers, raises, lifted, to, rule, types = False, False, 0.0, None, None, set()
        for a, b in itertools.product(reps, reps):
            if a == b:
                continue
            for ta, tb in (('track', 'track'), ('track', 'via'), ('via', 'track'), ('via', 'via')):
                p_, _r = _value(dr, None, a, ta, b, tb, layers)
                q_, gr = _value(dr, None, a, ta, b, tb, layers, groups_a=(g,))
                if q_ < p_ - 1e-9:
                    lowers = True
                    types.add(ta)
                    if p_ > lifted:
                        lifted, to, rule = p_, q_, gr
                elif q_ > max(p_, base) + 1e-9:
                    raises = True
        if lowers and not raises:
            got = (g, rule, sorted(types), lifted, to)
            break
        skipped.append(f"group '{g}': " + ('its membership raises a clearance too' if raises
                                           else 'its membership lifts no clearance of the board\'s nets'))
    if got is None:
        return EscapePlan(None, None, (), 0.0, 0.0, [], skipped) if skipped else None
    g, rule, types, lifted, to = got
    run = max(0.0, lifted - to)
    import route_bus as rb
    from bga_fanout.grid import analyze_bga_grid
    arrays = []
    for ref, fp in pcb.footprints.items():
        if len(fp.pads) < 9 or not rb.is_array(fp):
            continue
        gr = analyze_bga_grid(fp)
        cu = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
        xs, ys = [p.global_x for p in cu], [p.global_y for p in cu]
        box = (min(xs) - gr.pitch_x - run, min(ys) - gr.pitch_y - run,
               max(xs) + gr.pitch_x + run, max(ys) + gr.pitch_y + run)
        arrays.append((ref, tuple(round(v, 6) for v in box), {p.net_id for p in fp.pads if p.net_id}))
    return EscapePlan(g, rule, types, lifted, to, arrays, skipped)


_PLANS = {}


def plan_of(path, pcb=None):
    """escape_plan of the board at `path`, kept for the process by the rules file's text and the arrays' pads (the
    step's boards share both): None at once where the board has no rules file or its rules name no group"""
    dru = _dru(path)
    if not os.path.isfile(dru):
        return None
    try:
        text = open(dru, encoding='utf-8').read()
    except OSError:
        return None
    if 'memberofgroup' not in text.lower():
        return None
    if pcb is None:
        import route_bus as rb
        pcb = rb.parse_kicad_pcb_quiet(path)
    key = (text, tuple(sorted((r, round(f.x, 4), round(f.y, 4), round(f.rotation or 0, 3))
                              for r, f in pcb.footprints.items() if len(f.pads) >= 9)))
    import rules as _rules
    key = key + (_rules.active().clearance,)
    if key not in _PLANS:
        _PLANS[key] = escape_plan(path, pcb)
    return _PLANS[key]


def _inside(box, x, y, eps=1e-6):
    return box[0] - eps <= x <= box[2] + eps and box[1] - eps <= y <= box[3] + eps


def _clip_out(box, x0, y0, x1, y1):
    """the point where the segment from (x0, y0), inside `box`, to (x1, y1), outside it, leaves the box"""
    t = 1.0
    for d, lo, hi, p in ((x1 - x0, box[0], box[2], x0), (y1 - y0, box[1], box[3], y0)):
        if d > 0:
            t = min(t, (hi - p) / d)
        elif d < 0:
            t = min(t, (lo - p) / d)
    return x0 + t * (x1 - x0), y0 + t * (y1 - y0)


_SEG_RE = re.compile(r'\((segment|via)[\s)]')
_START = re.compile(r'\(start\s+(-?[\d.]+)\s+(-?[\d.]+)\)')
_END = re.compile(r'\(end\s+(-?[\d.]+)\s+(-?[\d.]+)\)')
_AT = re.compile(r'\(at\s+(-?[\d.]+)\s+(-?[\d.]+)\)')
_UID = re.compile(r'\((uuid|tstamp)\s+"?([0-9a-fA-F-]{36})"?\)')
_NETNUM = re.compile(r'\(net\s+(\d+)\)')
_VERSION = re.compile(r'\(version\s+(\d+)\)')


def _fmt(v):
    s = f'{v:.6f}'.rstrip('0').rstrip('.')
    return '0' if s in ('-0', '') else s


def block_uid(block):
    m = _UID.search(block)
    return m.group(2).lower() if m else None


def _group_uuid(name):
    return str(_uuid.uuid5(_uuid.NAMESPACE_URL, 'krt-bus-step-escape-group:' + name))


def _member_uuids_of_others(text, own):
    """the uuids other groups of the file list (an item is a member of one group at most)"""
    from kicad_parser import find_matching_paren
    out = set()
    for m in re.finditer(r'\(group\s+"', text):
        block = text[m.start():find_matching_paren(text, m.start())]
        if own in block.lower():
            continue
        mem = re.search(r'\(members\b', block)
        if mem:
            out |= {u.lower() for u in re.findall(r'"?([0-9a-fA-F-]{36})"?', block[mem.start():])}
    return out


def stamp_text(text, pcb, plan):
    """`text` (a board file; `pcb` it parsed) with the plan's escape group written: (text, counts {'tracks', 'vias',
    'split', 'in_other_group', 'by_array': {ref: members}}). The group's block of an earlier stamp is dropped first,
    and every member chosen again, so a stamp of a stamped board is the same board"""
    from kicad_parser import find_matching_paren
    gid = _group_uuid(plan.group)
    # (the step's own block of an earlier stamp out)
    m = re.search(r'\(group\s+"(?:[^"\\]|\\.)*"\s*\((?:uuid|id)\s+"?' + re.escape(gid), text)
    if m:
        k = find_matching_paren(text, m.start())
        j = text.rfind('\n', 0, m.start())
        text = text[:j if j >= 0 and not text[j:m.start()].strip() else m.start()] + text[k:]
    others = _member_uuids_of_others(text, gid)
    by_name = {n.name: i for i, n in pcb.nets.items() if n.name}
    tag_v8 = int((_VERSION.search(text[:400]) or [0, 20240108])[1]) >= 20231212
    counts = {'tracks': 0, 'vias': 0, 'split': 0, 'in_other_group': 0, 'by_array': {}}

    def on_edge(box, x, y, eps=1e-4):
        return _inside(box, x, y, eps) and min(abs(x - box[0]), abs(x - box[2]), abs(y - box[1]),
                                               abs(y - box[3])) < eps
    members = []
    out, i = [], 0
    lifts_track, lifts_via = 'track' in plan.types, 'via' in plan.types
    from coherent_nets import block_net_name
    for mm in _SEG_RE.finditer(text):
        j = mm.start()
        if j < i:
            continue
        k = find_matching_paren(text, j)
        block = text[j:k]
        kind = mm.group(1)
        nn = _NETNUM.search(block)
        net = int(nn.group(1)) if nn else by_name.get(block_net_name(block) or '', 0)
        if not net or (kind == 'segment' and not lifts_track) or (kind == 'via' and not lifts_via):
            continue
        hit = None
        if kind == 'via':
            a = _AT.search(block)
            if a:
                x, y = float(a.group(1)), float(a.group(2))
                hit = next(((ref, box) for ref, box, nets in plan.arrays if net in nets and _inside(box, x, y)), None)
            if hit is None:
                continue
            u = block_uid(block)
            if u is None:
                continue
            if u in others:
                counts['in_other_group'] += 1
                continue
            members.append(u)
            counts['vias'] += 1
            counts['by_array'][hit[0]] = counts['by_array'].get(hit[0], 0) + 1
            continue
        s_, e_ = _START.search(block), _END.search(block)
        if not s_ or not e_:
            continue
        x0, y0, x1, y1 = (float(s_.group(1)), float(s_.group(2)), float(e_.group(1)), float(e_.group(2)))
        for ref, box, nets in plan.arrays:
            if net not in nets:
                continue
            a_in, b_in = _inside(box, x0, y0), _inside(box, x1, y1)
            if a_in or b_in:
                hit = (ref, box, a_in, b_in)
                break
        if hit is None:
            continue
        u = block_uid(block)
        if u is None:
            continue
        if u in others:
            counts['in_other_group'] += 1
            continue
        ref, box, a_in, b_in = hit
        if not (a_in and b_in):
            # (one end inside: split at the box's edge, the inner piece the member, the outer a track of its own)
            if a_in:
                px, py = _clip_out(box, x0, y0, x1, y1)
            else:
                px, py = _clip_out(box, x1, y1, x0, y0)
            if math.hypot(px - (x1 if a_in else x0), py - (y1 if a_in else y0)) < 1e-4:
                pass                           # (the outer end on the edge: the whole track inside)
            elif math.hypot(px - (x0 if a_in else x1), py - (y0 if a_in else y1)) < 1e-4:
                continue                       # (the inner end on the edge: the track outside)
            else:
                pt = f'{_fmt(px)} {_fmt(py)}'
                inner = (block.replace(e_.group(0), f'(end {pt})') if a_in
                         else block.replace(s_.group(0), f'(start {pt})'))
                outer_uid = str(_uuid.uuid5(_uuid.NAMESPACE_URL, f'krt-escape-split:{u}:{pt}'))
                outer = (block.replace(s_.group(0), f'(start {pt})') if a_in
                         else block.replace(e_.group(0), f'(end {pt})'))
                outer = _UID.sub(lambda m_: (f'({m_.group(1)} "{outer_uid}")' if '"' in m_.group(0)
                                             else f'({m_.group(1)} {outer_uid})'), outer, count=1)
                ws = text[text.rfind('\n', 0, j) + 1:j]
                out.append(text[i:j] + inner + '\n' + ws + outer)
                i = k
                counts['split'] += 1        # (a member ending on the box's edge: the piece of a track split there)
                members.append(u)
                counts['tracks'] += 1
                counts['by_array'][ref] = counts['by_array'].get(ref, 0) + 1
                continue
        members.append(u)
        counts['tracks'] += 1
        counts['by_array'][ref] = counts['by_array'].get(ref, 0) + 1
        if on_edge(box, x0, y0) or on_edge(box, x1, y1):
            counts['split'] += 1            # (a piece an earlier stamp split at the box's edge)
    out.append(text[i:])
    text = ''.join(out)
    if members:
        q = (lambda u_: f'"{u_}"') if tag_v8 else (lambda u_: u_)
        lines = [f'\t(group "{plan.group}"', f'\t\t({"uuid" if tag_v8 else "id"} {q(gid)})', '\t\t(members']
        for c in range(0, len(members), 4):
            lines.append('\t\t\t' + ' '.join(q(u_) for u_ in members[c:c + 4]))
        lines.append('\t\t)')
        lines.append('\t)')
        e = text.rstrip().rfind(')')
        text = text[:e].rstrip('\n') + '\n' + '\n'.join(lines) + '\n' + text[e:]
    return text, counts


def stamp_file(path, log=None):
    """the escape group written into the board at `path`, in place (stamp_text): its counts, or None where the board's
    rules name no group the step can write (the file untouched)"""
    import route_bus as rb
    if not path or not os.path.isfile(path):
        return None
    plan = plan_of(path)
    if plan is None or plan.group is None:
        return None
    text = open(path, encoding='utf-8').read()
    pcb = rb.parse_kicad_pcb_quiet(path)
    new, counts = stamp_text(text, pcb, plan)
    if new != text:
        with open(path, 'w', encoding='utf-8') as f:
            f.write(new)
    counts = dict(counts, group=plan.group, rule=plan.rule, types=list(plan.types), skipped=list(plan.skipped),
                  box_grown=round(plan.run, 6), lifted=plan.lifted, to=plan.to)
    if log:
        log(f"escape group '{plan.group}' (rule '{plan.rule}'): {counts['tracks']} track(s), {counts['vias']} "
            f"via(s), {counts['split']} of them pieces split at an escape box's edge"
            + (f", {counts['in_other_group']} left in another group" if counts['in_other_group'] else '')
            + ' -- ' + ', '.join(f'{r}: {n}' for r, n in sorted(counts['by_array'].items())))
    return counts


def save(pt):
    """the table `pt` in a file named by its content (rules.Rules.pairs): a run's stages read it, each in its own
    process (rules.pair_view)"""
    import hashlib
    import json
    import tempfile
    text = json.dumps(pt.to_json(), sort_keys=True)
    d = os.path.join(tempfile.gettempdir(), 'krt_pairs')
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, hashlib.sha1(text.encode()).hexdigest() + '.json')
    if not os.path.isfile(path):
        tmp = path + f'.{os.getpid()}'
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(text)
        os.replace(tmp, path)
    return path


def field_unheld(board, pcb, refs, pt, run_rules):
    """[{rule, kind, why}] each rule of the table `pt` that a ball field of the group's parts `refs` cannot hold --
    two kinds of nets both with balls in the array, whose tracks the rule spaces wider than the array's neighbouring
    lattice lines can stand (half its pitch less an escape track) -- where the board names no group that lifts it
    there (escape_plan): the step lays the field at its one clearance, and says so by the rule's name"""
    import route_bus as rb
    from bga_fanout.grid import analyze_bga_grid
    plan = plan_of(board, pcb)
    out, seen = [], set()
    t = pt.values.get('track/track')
    for ref in dict.fromkeys(refs):
        fp = pcb.footprints.get(ref)
        if fp is None or len(fp.pads) < 9 or not rb.is_array(fp):
            continue
        g = analyze_bga_grid(fp)
        gap = min(g.pitch_x, g.pitch_y) / 2 - max(run_rules.track, run_rules.fan_track)
        kinds = sorted({pt.kind(p.net_name) for p in fp.pads if p.net_id and pt.kind(p.net_name) is not None})
        for i, j in itertools.combinations_with_replacement(kinds, 2):
            v, rn = t[i][j], pt.rules['track/track'][i][j]
            if rn is None or v <= gap + 1e-9 or rn in seen:
                continue
            if plan is not None and plan.group is not None and v <= plan.lifted + 1e-9:
                continue
            seen.add(rn)
            out.append(dict(rule=rn, kind='clearance',
                            why=f'clearance {v:g} mm between two kinds of nets\' tracks inside the ball field of '
                                f'{ref}, whose neighbouring lattice lines stand {gap:g} mm apart, and the board\'s '
                                f'rules name no group that lifts it there: the step lays the field at its one '
                                f'clearance'))
    return out


def field_boxes(path, pcb):
    """the boxes inside which the step lays its copper at its one clearance, whatever the kinds: each ball array's
    escape box where the board names a group that lifts the larger clearances there (escape_plan), else each array's
    lattice (its balls' box grown by a pitch) -- where the field cannot hold them and the step says so by the rule's
    name (field_unheld). [(x0, y0, x1, y1)], in the frame of the board at `path`"""
    plan = plan_of(path, pcb) if path else None
    if plan is not None and plan.group is not None:
        return [b for _r, b, _n in plan.arrays]
    import route_bus as rb
    from bga_fanout.grid import analyze_bga_grid
    out = []
    for fp in pcb.footprints.values():
        if len(fp.pads) < 9 or not rb.is_array(fp):
            continue
        g = analyze_bga_grid(fp)
        cu = [p for p in fp.pads if p.pad_type != 'np_thru_hole']
        xs, ys = [p.global_x for p in cu], [p.global_y for p in cu]
        out.append((min(xs) - g.pitch_x, min(ys) - g.pitch_y, max(xs) + g.pitch_x, max(ys) + g.pitch_y))
    return out


class PairView:
    """A pair table (pair_rules.PairTable's JSON) read by the chain's stages: `delta(a, b)` what the board's rules ask
    between the copper of nets a and b over the run's clearance, by a net's full name or its last path part (the whole
    route's lane names, coherent_nets.net_keys), 0.0 for every pair no rule asks more of"""

    def __init__(self, d):
        self.base = float(d['base'])
        self.values = d['values']
        self.kind = dict(d['kinds'])
        last = {}
        for nm, k in d['kinds'].items():
            last.setdefault(nm.split('/')[-1], set()).add(k)
        for nm, ks in last.items():
            if len(ks) == 1:
                self.kind.setdefault(nm, next(iter(ks)))

    def delta(self, a, b, ta='track', tb='track'):
        ka, kb = self.kind.get(a), self.kind.get(b)
        if ka is None or kb is None:
            return 0.0
        t = self.values.get(f'{ta}/{tb}') or self.values.get(f'{tb}/{ta}')
        return max(0.0, t[ka][kb] - self.base)

    def largest(self):
        return max(v for t in self.values.values() for row in t for v in row) - self.base


_PAIR_VIEWS = {}


def pair_view(rules=None):
    """The pair table of the run's rules (`rules`, else rules.active()), or None: every pair of nets at the one
    clearance"""
    import rules as _rules
    r = rules or _rules.active()
    p = getattr(r, 'pairs', None)
    if not p:
        return None
    if p not in _PAIR_VIEWS:
        import json
        with open(p, encoding='utf-8') as f:
            _PAIR_VIEWS[p] = PairView(json.load(f))
    return _PAIR_VIEWS[p]
