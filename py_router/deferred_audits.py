"""End-of-run audits a route step leaves to the chain's last route step.

A route step ends with passes that only DISCLOSE: they change no copper and
decide nothing. A chain of route steps over one board ran each of them once
per step, on a board the next step was about to change. With `--defer-audits`
(batch_route `defer_audits`) a step skips them and records what it owes in the
board's tool records (`KEY`, carried down the chain with the project); the
next route step WITHOUT the flag runs them once, over the whole board, and
clears the record. A step that defers always says so, on the console, in
JSON_SUMMARY_MIN and in --json-out (`deferred_audits`), so a deferred audit
is never read as a clean one.

What is deferred, and what the last step reads for it:

* final_regrade -- the re-grade of the written board (#1069). The last step
  grades the deferring steps' nets too (`nets`), reported apart from its own
  (`regrade.deferred`). A step that owns a pour net keeps its re-grade: the
  improvement gate reads it for that net.
* pour_cuts -- the pour-cut audit (#1260). The deferring step records each
  audited pour net's open pads on ITS input board (`pour_before`, the first
  step's reading wins); the last step compares the shipped board with that.
* pad_contacts, keepouts -- the pad contact/graze audit (#1680) and the
  keep-out audits. They read the whole board, so the last step's covers all.
* tap_vias -- the tap-via census (#1896), over every step's plane nets
  (`tap_nets`).
* rail_widths -- the one pass here that changes copper: the tracks of the nets
  asked for a power width drawn as wide as they fit (route._late_rail_widths).
  What it widens is room a later step no longer has. `rails` holds those nets
  and their widths, so the last step draws the rails of every step.

Not deferred: every other pass that changes copper, the improvement gate (it can
revert the step), the size and rule ledgers `--strict-sizes` exits on, and
the readings that compare with this step's own pre-cleanup snapshot.
"""
from typing import Dict, Iterable, List, Optional

KEY = 'deferred_audits'

#: key -> what the console calls it
AUDITS = {
    'final_regrade': 'final re-grade of the written board',
    'pour_cuts': 'pour-cut audit',
    'pad_contacts': 'pad contact and graze audit',
    'keepouts': 'keep-out audits',
    'tap_vias': 'tap-via census',
    'rail_widths': 'rail widths',
}


def pending(ns) -> Optional[Dict]:
    """The record deferring steps left in a records namespace, normalised, or
    None when nothing is owed (absent, empty or malformed)."""
    rec = (ns or {}).get(KEY)
    if not isinstance(rec, dict) or not rec.get('steps'):
        return None
    pb = rec.get('pour_before')
    return {
        'steps': int(rec.get('steps') or 0),
        'audits': [a for a in (rec.get('audits') or []) if a in AUDITS],
        'nets': sorted({str(n) for n in (rec.get('nets') or [])}),
        'pour_before': ({str(k): int(v) for k, v in pb.items()}
                        if isinstance(pb, dict) else {}),
        'tap_nets': sorted({str(n) for n in (rec.get('tap_nets') or [])}),
        **({'rails': {str(k): float(v) for k, v in rec['rails'].items()}}
           if rec.get('rails') else {}),
    }


def merged(prior: Optional[Dict], audits: Iterable[str], nets: Iterable[str],
           pour_before: Optional[Dict[str, int]] = None,
           tap_nets: Iterable[str] = (),
           rails: Optional[Dict[str, float]] = None) -> Dict:
    """The record after one more deferring step: `prior` (pending()'s, or
    None) plus this step's. A pour net's first recorded reading stands."""
    p = prior or {}
    pb = dict(pour_before or {})
    pb.update(p.get('pour_before') or {})
    order = list(AUDITS)
    return {
        'steps': int(p.get('steps') or 0) + 1,
        'audits': sorted(set(p.get('audits') or ()) | set(audits),
                         key=order.index),
        'nets': sorted(set(p.get('nets') or ()) | set(nets)),
        'pour_before': {k: int(pb[k]) for k in sorted(pb)},
        'tap_nets': sorted(set(p.get('tap_nets') or ()) | set(tap_nets)),
        # (the width asked for last stands, as it is what the net is routed at)
        **({'rails': dict(sorted({**(p.get('rails') or {}),
                                  **(rails or {})}.items()))}
           if p.get('rails') or rails else {}),
    }


def names(audits: Iterable[str]) -> str:
    return ', '.join(AUDITS[a] for a in AUDITS if a in set(audits))


def format_deferred(audits: List[str]) -> str:
    """The deferring step's console line."""
    return (f"DEFERRED (--defer-audits), NOT run on this step's board: "
            f"{names(audits)}. The next route step without --defer-audits "
            f"runs them over the whole board; until it has, none of them has "
            f"passed.")


def format_owed(rec: Dict) -> str:
    """The line of a step that runs what earlier steps deferred."""
    return (f"Deferred audits of {rec['steps']} earlier route step(s) run "
            f"here, over the whole board: {names(rec['audits'])}"
            + (f" ({len(rec['nets'])} net(s) of those steps re-graded)"
               if rec['nets'] else ''))


def format_pending(rec: Dict, why: str = '') -> str:
    """The line of a step without the flag that runs none of what earlier
    steps deferred (`why`: it routed nothing), so it is still owed."""
    return (f"STILL OWED: {rec['steps']} earlier route step(s) deferred their "
            f"end-of-run audits ({names(rec['audits'])}) and this step ran "
            f"none of them{(' (' + why + ')') if why else ''}: until a route "
            f"step that routes runs them, grade the board with "
            f"check_connected.py and check_drc.py")


def owed_here(ns, why: str = '') -> Optional[List[str]]:
    """For a step without the flag that runs no end-of-run audits (it routed
    nothing): the audits earlier steps left owed, said on the console, or
    None when nothing is owed. The record stays as it was."""
    rec = pending(ns)
    if rec is None:
        return None
    print(f"  {format_pending(rec, why)}")
    return list(rec['audits'])


# The record this step leaves, for the step boundary to persist: None = leave
# the board's record as it is, {} = clear it (the owed audits ran here).
_note: List[Optional[Dict]] = [None]


def note(record: Optional[Dict]) -> None:
    _note[0] = record


def consume() -> Optional[Dict]:
    r = _note[0]
    _note[0] = None
    return r
