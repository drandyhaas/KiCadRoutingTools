"""Keep-away rule splitter, free of the numeric engine's startup cost.

The GUI only needs to split a specs string into one token per rule. Keeping
that helper here lets both plugin tabs open without loading numpy.
"""
import re
from typing import List


def split_keep_away_specs(specs) -> List[str]:
    """One token per rule. A CLI value or the GUI's text may hold several
    rules separated by whitespace or ';'."""
    if not specs:
        return []
    if isinstance(specs, str):
        specs = [specs]
    out = []
    for s in specs:
        out.extend(t for t in re.split(r'[;\s]+', s or '') if t)
    return out
