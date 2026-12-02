#!/usr/bin/env python3
"""Fetch set-8 .kicad_pcb sources listed in manifest_set8.json (raw download).

Mirrors fetch_set5.py but reads manifest_set8.json and downloads into
$STRESS_DIR/sources/github_set8/. Set 8 is a 15-board mix of easy/medium/hard
open-hardware boards themed around mechanical keyboards / HID input devices
(split keyboards, macropads, trackball modules) and sensor/instrumentation
boards (environmental sensors, spectrometers, data acquisition).
After fetching, run `bash prep_set8.sh` (needs KiCad's bundled python / pcbnew)
to produce boards_set8/ (routed reference) + boards_unrouted_set8/ (stripped).

  python3 fetch_set8.py
  bash prep_set8.sh
"""
import json
import os
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
STRESS = Path(os.environ.get("STRESS_DIR", str(Path.home() / "Documents/kicad_stress_test")))
MANIFEST = HERE / "manifest_set8.json"


def main():
    boards = json.loads(MANIFEST.read_text())
    out_dir = STRESS / "sources/github_set8"
    out_dir.mkdir(parents=True, exist_ok=True)
    ok = 0
    for b in boards:
        dest = out_dir / Path(b["file"]).name
        r = subprocess.run(["curl", "-sL", "--fail", b["raw_url"], "-o", str(dest)],
                           capture_output=True)
        if r.returncode != 0 or not dest.exists() or dest.stat().st_size == 0:
            print(f"  FAIL {b['repo']}  <- {b['raw_url']}")
            continue
        # sibling .kicad_pro: never drop it (see CLAUDE.md #441 -- a board without
        # its project file resolves its DRC floor from the STOCK netclass).
        # Not the .kicad_dru: the recorded set was built without one, and every
        # routing step reads it, so fetching it would change what gets routed.
        pro_url = b["raw_url"][: -len(".kicad_pcb")] + ".kicad_pro"
        subprocess.run(["curl", "-sL", "--fail", pro_url, "-o",
                        str(dest.with_suffix(".kicad_pro"))], capture_output=True)
        ok += 1
        print(f"  OK  {b['repo']:42} {dest.stat().st_size // 1024}KB  [{b.get('tier','?')}]")
    print(f"\n{ok}/{len(boards)} set-8 sources -> {out_dir}")
    return 0 if ok == len(boards) else 1


if __name__ == "__main__":
    sys.exit(main())
