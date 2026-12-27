#!/usr/bin/env python3
"""Pair two cloud arms board by board from their _raw rows, the way the v0.22.1
validation was scored: a board counts when its chain completed in BOTH arms
with the same final board; totals, direction, and every non-zero delta.

    python3 tests/stress/pair_arms.py <baseline wave dir> <new wave dir> [--any-final] [--top N]

--any-final pairs boards whose two arms ran DIFFERENT chains (the autorouter
arm against a replay arm): the board and its grader are the same, the final
board's name is not. nets_total is NOT a pairing key there: check_connected
counts a net only when it carries a track, a via or a pour or is unrouted, so
a one-pad net counts in the arm that pours it and not in the other, and two
chains that pour differently grade different totals of one input. The boards
whose totals differ are listed.

Then the boards by name on which KiCad's DRC has violations our check has not
(`kicad_only`; `!!` above a handful): drc_real says nothing about those.

Then the COST of the comparable boards: wall seconds, CPU seconds (user + sys
of each step's process tree) and peak RSS (the largest step's process tree,
sampled every 0.5 s), totals and the --top N (10) boards each moved most, and
CPU seconds per tool. Wall time follows how loaded a cloud host was; CPU
seconds do much less, but still scale with the processor, so a row carries its
host's CPU model (ab_replay_grade.host_info) and a board whose two rows ran on
different models is marked `*`. Rows from before a figure was recorded (CPU by
tool, the host) simply leave it out.

rank_arms.py needs a control arm inside ONE sweep and cannot score a single-arm
wave; this reads the harvested rows directly. Reproduces the recorded
v0.22.0 -> v0.22.1 numbers (149 boards, real DRC 74 -> 40, 15/10/124)."""
import glob, json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ab_replay_grade import kicad_objections  # noqa: E402
def rows(d):
    out = {}
    for f in glob.glob(os.path.join(d, '_raw', '*', 'set*__*.json')):
        r = json.load(open(f)); out[(r['set'], r['board'])] = r
    return out
ANY_FINAL = '--any-final' in sys.argv[3:]
TOP = int(sys.argv[sys.argv.index('--top') + 1]) if '--top' in sys.argv[3:] else 10
base, new = rows(sys.argv[1]), rows(sys.argv[2])
keys = sorted(set(base) & set(new))
comp, skipped = [], []
for k in keys:
    b, n = base[k], new[k]
    if not (b.get('chain_complete') and n.get('chain_complete')):
        skipped.append((k, 'chain incomplete', b.get('chain_complete'), n.get('chain_complete'))); continue
    if not ANY_FINAL and b.get('final') != n.get('final'):
        skipped.append((k, 'final differs', b.get('final'), n.get('final'))); continue
    comp.append((k, b, n))
if ANY_FINAL:
    _nt = [(k, b.get('nets_total'), n.get('nets_total')) for k, b, n in comp
           if b.get('nets_total') != n.get('nets_total')]
    print(f"nets_total differs on {len(_nt)} paired board(s) (pours counted differently):")
    for k, a, c in _nt:
        print(f"  {k[0]}/{k[1]}: {a} vs {c}")
def tot(field, which): return sum((r[which].get(field) or 0) for r in comp)
print(f"boards in both arms: {len(keys)}; comparable: {len(comp)}; skipped: {len(skipped)}")
for k, why, a, b in skipped: print(f"  skip {k[0]}/{k[1]}: {why} ({a} vs {b})")
print()
print(f"{'':28s} {'base':>6s} {'new':>6s} {'delta':>6s}")
for field in ('drc_real', 'nets_incomplete', 'kicad_drc'):
    bo = sum((b.get(field) or 0) for _, b, n in comp); nw = sum((n.get(field) or 0) for _, b, n in comp)
    print(f"{field:28s} {bo:6d} {nw:6d} {nw-bo:+6d}")
better = worse = tied = 0
deltas = []
for k, b, n in comp:
    d = ((n.get('drc_real') or 0) - (b.get('drc_real') or 0), (n.get('nets_incomplete') or 0) - (b.get('nets_incomplete') or 0))
    s = d[0] + d[1]
    if s < 0: better += 1
    elif s > 0: worse += 1
    else: tied += 1
    if d != (0, 0): deltas.append((s, k, b, n, d))
print(f"\ndirection (drc_real + nets_incomplete): {better} better / {worse} worse / {tied} tied")
print("\n" + "\n".join(kicad_objections([(f"{k[0]}/{k[1]}", b, n) for k, b, n in comp])))
print("\nper-board deltas (new - base), worst first:")
for s, k, b, n, d in sorted(deltas, key=lambda t: -t[0]):
    print(f"  {k[0]:>5s}/{k[1]:32s} drc {b.get('drc_real'):>3} -> {n.get('drc_real'):>3} ({d[0]:+d})   nets {b.get('nets_incomplete'):>3} -> {n.get('nets_incomplete'):>3} ({d[1]:+d})")
cb = sum(b.get('cpu_seconds') or 0 for _, b, n in comp); cn = sum(n.get('cpu_seconds') or 0 for _, b, n in comp)
print(f"\ncpu_seconds total: base {cb:.0f}  new {cn:.0f}  ({(cn/cb-1)*100:+.1f}%)" if cb else "")


# ---- cost: wall, CPU, peak RSS -------------------------------------------------
def fig(r, field):
    """a row's positive figure, else None (0.0 is "not measured": a Windows replay has no CPU figure)"""
    v = r.get(field)
    return v if isinstance(v, (int, float)) and v > 0 else None


def model(r):
    return (r.get('host') or {}).get('cpu_model')


def pct(a, b):
    return f"{(b / a - 1) * 100:+.1f}%" if a else "  n/a"


def mark(b, n):
    """'*' where the two rows ran on different CPU models (their CPU seconds do not compare)"""
    return '*' if model(b) and model(n) and model(b) != model(n) else ' '


print(f"\ncost (boards with the figure in both arms):")
print(f"{'':28s} {'boards':>6s} {'base':>10s} {'new':>10s} {'delta':>8s}")
for label, field in (('wall seconds', 'total_seconds'), ('CPU seconds', 'cpu_seconds'),
                     ('peak RSS MB, summed', 'peak_rss_mb')):
    both = [(fig(b, field), fig(n, field)) for _, b, n in comp if fig(b, field) and fig(n, field)]
    if both:
        sb, sn = sum(x for x, _ in both), sum(y for _, y in both)
        print(f"{label:28s} {len(both):6d} {sb:10.0f} {sn:10.0f} {pct(sb, sn):>8s}")
mb = {}
for which, rs in (('base', [b for _, b, n in comp]), ('new', [n for _, b, n in comp])):
    for r in rs:
        mb.setdefault(which, {}).setdefault(model(r) or 'not recorded', 0)
        mb[which][model(r) or 'not recorded'] += 1
for which in ('base', 'new'):
    print(f"hosts, {which}: " + ', '.join(f"{m} x{c}" for m, c in sorted(mb.get(which, {}).items(), key=lambda kv: -kv[1])))
diff_host = sum(1 for _, b, n in comp if mark(b, n) == '*')
if diff_host:
    print(f"  {diff_host} board(s) ran on a different CPU model in each arm (marked *): their CPU seconds do not compare")

tools = {}
for _, b, n in comp:
    tb, tn = b.get('cpu_by_tool'), n.get('cpu_by_tool')
    if not (tb and tn):
        continue
    for tool in set(tb) | set(tn):
        t2 = tools.setdefault(tool, [0.0, 0.0, 0])
        t2[0] += tb.get(tool, 0.0)
        t2[1] += tn.get(tool, 0.0)
        t2[2] += 1
if tools:
    print(f"\nCPU seconds by tool (boards with CPU by tool in both arms):")
    for tool, (sb, sn, k) in sorted(tools.items(), key=lambda kv: -abs(kv[1][1] - kv[1][0])):
        if max(sb, sn) >= 1:
            print(f"  {tool:26s} {k:4d} boards {sb:10.0f} -> {sn:10.0f} {pct(sb, sn):>8s}")


def movers(field, unit):
    rows = [(fig(n, field) - fig(b, field), k, b, n) for k, b, n in comp if fig(b, field) and fig(n, field)]
    rows.sort(key=lambda r: -abs(r[0]))
    return rows[:TOP]


rows = movers('cpu_seconds', 's')
if rows:
    print(f"\nthe {len(rows)} boards whose CPU seconds moved most (wall beside it):")
    for d, k, b, n in rows:
        print(f"  {mark(b, n)}{k[0]:>5s}/{k[1]:32s} CPU {fig(b, 'cpu_seconds'):8.0f} -> {fig(n, 'cpu_seconds'):8.0f} "
              f"({d:+8.0f} s, {pct(fig(b, 'cpu_seconds'), fig(n, 'cpu_seconds'))})   "
              f"wall {b.get('total_seconds') or 0:8.0f} -> {n.get('total_seconds') or 0:8.0f}")
rows = movers('peak_rss_mb', 'MB')
if rows:
    print(f"\nthe {len(rows)} boards whose peak RSS moved most (the step that peaked, new arm):")
    for d, k, b, n in rows:
        pt = n.get('peak_by_tool') or {}
        top = max(pt, key=pt.get) if pt else '?'
        print(f"  {k[0]:>5s}/{k[1]:32s} {fig(b, 'peak_rss_mb'):8.0f} -> {fig(n, 'peak_rss_mb'):8.0f} MB "
              f"({d:+7.0f}, {pct(fig(b, 'peak_rss_mb'), fig(n, 'peak_rss_mb'))})   {top}")
