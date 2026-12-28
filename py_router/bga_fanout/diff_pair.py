"""
Differential pair detection and routing utilities.

Functions for finding and processing differential pairs in BGA footprints.
"""
from __future__ import annotations

from collections import Counter
from typing import Dict, List, Optional, Sequence

from kicad_parser import Footprint
from net_queries import board_net_names, extract_diff_pair_base, matches_diff_pair_patterns, matches_net_filter
from bga_fanout.types import DiffPairPads


def find_differential_pairs(footprint: Footprint,
                           diff_pair_patterns: List[str],
                           net_names=None) -> Dict[str, DiffPairPads]:
    """
    Find all differential pairs in a footprint matching the given patterns.

    A pair is selected when *either* half matches the patterns (see
    matches_diff_pair_patterns), so a glob that only catches one half (e.g.
    '*_P') or an explicit base name still pulls in the complete pair and both
    siblings escape together. (issue #120)

    Args:
        footprint: The footprint to search
        diff_pair_patterns: Glob patterns for nets to treat as diff pairs
        net_names: The board's net names (net_queries.board_net_names): a
            literal naming a net, or a pair's base, names that one alone

    Returns:
        Dict mapping base_name to DiffPairPads
    """
    # Key by (base_name, suffix style) so nets only pair within the same naming
    # convention (e.g. CLK+ pairs with CLK-, never with an unrelated CLK_N)
    pairs: Dict[tuple, DiffPairPads] = {}
    matched_keys = set()
    halves = []

    # Collect all diff-pair halves, regardless of pattern, so a pattern that
    # only catches one half can still pull in its sibling below.
    for pad in footprint.pads:
        if not pad.net_name or pad.net_id == 0:
            continue

        # Try to extract diff pair info
        result = extract_diff_pair_base(pad.net_name)
        if result is None:
            continue

        base_name, is_p, style = result
        key = (base_name, style)

        if key not in pairs:
            pairs[key] = DiffPairPads(base_name=base_name)

        if is_p:
            pairs[key].p_pad = pad
        else:
            pairs[key].n_pad = pad
        halves.append((pad.net_name, base_name, key))

    bases = {k[0] for k in pairs}
    for net_name, base_name, key in halves:
        if matches_diff_pair_patterns(net_name, base_name, diff_pair_patterns, net_names, bases):
            matched_keys.add(key)

    # Filter to only complete pairs whose key was matched, keyed by base name
    # (disambiguate with the suffix style in the unlikely case two conventions
    # share a base name)
    complete_pairs: Dict[str, DiffPairPads] = {}
    for key, pair in pairs.items():
        if key not in matched_keys:
            continue
        if not pair.is_complete:
            continue
        base_name, style = key
        name = base_name if base_name not in complete_pairs else f"{base_name}({style})"
        complete_pairs[name] = pair

    return complete_pairs


def own_pairs(footprint: Footprint, pcb_data, net_filter: Optional[List[str]] = None, patterns: Sequence[str] = ('*',)) -> List[str]:
    """The differential pairs of a part as the names of their nets say them, the way `diff_pair_patterns` takes them: the
    names of both nets of each pair (that PATTERNS name) whose two balls this call fans out and which has somewhere to go.
    The one line of a pair has as many balls on the part as the other: a + with four and a - with one are a supply's poles."""
    names, balls = board_net_names(pcb_data), Counter(p.net_id for p in footprint.pads)

    def goes(pad):
        return (len(pcb_data.pads_by_net.get(pad.net_id, ())) > 1
                and (not net_filter or matches_net_filter(pad.net_name, net_filter, names)))
    return [p.net_name for q in find_differential_pairs(footprint, list(patterns), names).values()
            if goes(q.p_pad) and goes(q.n_pad) and balls[q.p_pad.net_id] == balls[q.n_pad.net_id] for p in (q.p_pad, q.n_pad)]
