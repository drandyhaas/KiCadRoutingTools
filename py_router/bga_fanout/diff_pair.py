"""
Differential pair detection and routing utilities.

Functions for finding and processing differential pairs in BGA footprints.
"""
from __future__ import annotations

from collections import Counter
from typing import Dict, List, Optional, Sequence

from kicad_parser import Footprint
from board_pairs import board_pairs, pairs_by_name
from net_queries import board_net_names, extract_diff_pair_base, matches_diff_pair_patterns, matches_net_filter, names_its_nets
from bga_fanout.types import DiffPairPads


def find_differential_pairs(footprint: Footprint,
                           diff_pair_patterns: List[str],
                           pcb_data=None) -> Dict[str, DiffPairPads]:
    """
    Find all differential pairs in a footprint matching the given patterns.

    A pair is selected when *either* half matches the patterns (see
    matches_diff_pair_patterns), so a glob that only catches one half (e.g.
    '*_P') or an explicit base name still pulls in the complete pair and both
    siblings escape together. (issue #120)

    Args:
        footprint: The footprint to search
        diff_pair_patterns: Glob patterns for nets to treat as diff pairs
        pcb_data: The board. Its pairs are what every step takes for one
            (board_pairs), and a literal naming one of its nets, or a pair's
            base, names that one alone. None: the names of the pads' nets
            alone say it

    Returns:
        Dict mapping base_name to DiffPairPads
    """
    pads = {pad.net_name: pad for pad in footprint.pads if pad.net_name and pad.net_id}
    if pcb_data is None:
        names, its = None, pairs_by_name(pads)
    else:
        names, both = board_net_names(pcb_data), board_pairs(pcb_data)
        its = [*both.pairs, *(q for q in both.none if names_its_nets(q, diff_pair_patterns))]
    # (in the order of the part's pads)
    at = {name: i for i, name in reversed(list(enumerate(pad.net_name for pad in footprint.pads)))}
    its = sorted((q for q in its if q.p in pads and q.n in pads), key=lambda q: min(at[q.p], at[q.n]))
    bases = {q.base for q in its}
    out: Dict[str, DiffPairPads] = {}
    for q in its:
        if any(matches_diff_pair_patterns(name, q.base, diff_pair_patterns, names, bases) for name in (q.p, q.n)):
            # (the suffix style tells two apart in the unlikely case that two conventions share a base name)
            name = q.base if q.base not in out else f"{q.base}({extract_diff_pair_base(q.p)[2]})"
            out[name] = DiffPairPads(base_name=q.base, p_pad=pads[q.p], n_pad=pads[q.n])
    return out


def own_pairs(footprint: Footprint, pcb_data, net_filter: Optional[List[str]] = None, patterns: Sequence[str] = ('*',)) -> List[str]:
    """The differential pairs of a part as the names of their nets say them, the way `diff_pair_patterns` takes them: the
    names of both nets of each pair (that PATTERNS name) whose two balls this call fans out and which has somewhere to go.
    The one line of a pair has as many balls on the part as the other: a + with four and a - with one are a supply's poles."""
    names, balls = board_net_names(pcb_data), Counter(p.net_id for p in footprint.pads)

    def goes(pad):
        return (len(pcb_data.pads_by_net.get(pad.net_id, ())) > 1
                and (not net_filter or matches_net_filter(pad.net_name, net_filter, names)))
    return [p.net_name for q in find_differential_pairs(footprint, list(patterns), pcb_data).values()
            if goes(q.p_pad) and goes(q.n_pad) and balls[q.p_pad.net_id] == balls[q.n_pad.net_id] for p in (q.p_pad, q.n_pad)]
