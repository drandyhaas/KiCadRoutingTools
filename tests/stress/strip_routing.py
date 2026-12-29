#!/usr/bin/env python3
"""The unrouted twin of a board whose routed reference is in place: `strip` of
prep_set2.py (what stays, what goes: its text), from $STRESS_DIR/boards_set1/ to
$STRESS_DIR/boards_unrouted_set1/.

pcbnew segfaults if you process several boards in one process: one name as argv.

Run with KiCad's bundled Python:
  .../Current/bin/python3 strip_routing.py <name>
"""
import os
import sys
from pathlib import Path

import pcbnew

sys.path.insert(0, str(Path(__file__).resolve().parent))
from prep_set2 import copy_siblings, strip  # noqa: E402

STRESS = Path(os.environ.get("STRESS_DIR", str(Path.home() / "Documents/kicad_stress_test")))


def main():
    if len(sys.argv) != 2:
        sys.exit('usage: strip_routing.py <name>   (boards_set1/<name>.kicad_pcb in $STRESS_DIR)')
    src = STRESS / "boards_set1" / f"{sys.argv[1]}.kicad_pcb"
    dst = STRESS / "boards_unrouted_set1" / src.name
    dst.parent.mkdir(parents=True, exist_ok=True)
    strip(pcbnew.LoadBoard(str(src)), str(dst))
    copy_siblings(str(src), str(dst))


if __name__ == "__main__":
    main()
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(0)          # (pcbnew's teardown segfaults: prep_set2.py)
