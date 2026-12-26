#!/usr/bin/env python3
"""#910: the opt-in delivery fill, and the trap it must not re-open.

A routed board ships zone OUTLINES with no `(filled_polygon ...)`. Opened in
KiCad before a refill -- or graded by `kicad-cli pcb drc` WITHOUT
`--refill-zones` -- it reports plane-net opens that are not real.

Invariants gated here:
  1. `write_filled_board` REFUSES rather than crashes where there is no KiCad
     (neither a python with pcbnew nor a kicad-cli), and leaves the destination
     untouched.
  2. It writes the destination only on success (no half-written deliverable).
  3. On a real zoned board it produces `filled_polygon` blocks, and the
     unconnected count read WITHOUT `--refill-zones` drops -- the phantom
     opens the step exists to remove. Measured on
     lvds_converter_dualclk_gnd with its fills stripped: 54 -> 42.
  4. The sibling `.kicad_pro` survives with every net class intact. This is
     the trap: a plain `pcbnew.SaveBoard` rewrites the project from KiCad's
     in-memory view and deletes every non-Default class.
  5. The CLI refuses (exit 1) and removes its output if a class went missing,
     rather than shipping a board graded against rules it no longer carries.
  6. The fill honours the board's `.kicad_dru` (#1494): a custom rule above
     the class clearance (copper 0.8 mm from any zone) is staged with the
     board, so KiCad grades the delivered pour clean against it. Staged with
     the `.kicad_pro` alone, flat_hierarchy's fill shipped 202 pad-to-zone
     errors against that rule while KiCad's own refill gave none.

Arms 3-6 need a KiCad: its bundled python, or the kicad-cli of KiCad 10 and
later. Without one the file exits 77 (SKIP), which `run_all` counts apart from
a pass -- it does NOT quietly report green.

Run:
    python3 tests/test_910_fill_for_delivery.py
"""

import json
import os
import shutil
import sys
import tempfile

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)
sys.path.insert(0, ROOT_DIR)
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_router'))  # #522
sys.path.insert(0, os.path.join(ROOT_DIR, 'py_tools'))  # #522

from run_utils import check, evidence, tool
from kicad_exact_fill import write_filled_board
from kicad_parser import find_matching_paren

#: Four `kicad-cli pcb drc` invocations (two here, two inside the CLI),
#: each capped at 600 s, plus two KiCad ZONE_FILLER subprocesses.
#: Measured ~90 s wall on this machine; declared with headroom for a
#: slower one rather than at the measurement.
RUN_ALL_TIMEOUT = 3000
SKIP_EXIT = 77

BOARD = os.path.join(ROOT_DIR, 'kicad_files',
                     'lvds_converter_dualclk_gnd.kicad_pcb')


def _strip_fills(src, dst):
    """A copy of `src` with every `(filled_polygon ...)` block removed."""
    with open(src, encoding='utf-8', errors='replace') as fh:
        t = fh.read()
    out, pos = [], 0
    while True:
        i = t.find('(filled_polygon', pos)
        if i < 0:
            break
        out.append(t[pos:i])
        pos = find_matching_paren(t, i)
    out.append(t[pos:])
    with open(dst, 'w', encoding='utf-8') as fh:
        fh.write(''.join(out))


def _classes(pcb):
    pro = os.path.splitext(pcb)[0] + '.kicad_pro'
    if not os.path.isfile(pro):
        return None
    with open(pro, encoding='utf-8') as fh:
        doc = json.load(fh)
    return {c.get('name')
            for c in (doc.get('net_settings') or {}).get('classes') or []}


def _rule_errors(pcb_path, rule):
    """How many errors kicad-cli's DRC (no refill) names `rule` on, or
    None without kicad-cli."""
    import subprocess
    from kicad_unconnected import find_kicad_cli
    cli = find_kicad_cli()
    if cli is None:
        return None
    out = pcb_path + '.drc.json'
    subprocess.run([cli, 'pcb', 'drc', '--format', 'json', '--severity-error',
                    '-o', out, pcb_path], capture_output=True, text=True, timeout=600)
    with open(out, encoding='utf-8') as fh:
        return fh.read().count(f"rule '{rule}'")


def main():
    fails = []

    def ck(name, cond, detail=''):
        print(f"  {'PASS' if cond else 'FAIL'}: {name}"
              + (f"   [{detail}]" if detail and not cond else ''))
        if not cond:
            fails.append(name)

    evidence(BOARD, 'the zoned fixture board')
    tmp = tempfile.mkdtemp(prefix='t910_')
    try:
        # --- 1/2: the refusal path, with no KiCad --------------------------
        import kicad_exact_fill as kef
        import kicad_oracle
        src = os.path.join(tmp, 'in.kicad_pcb')
        shutil.copyfile(BOARD, src)
        dst = os.path.join(tmp, 'out_refused.kicad_pcb')
        real = kef.find_kicad_python, kicad_oracle.find_kicad_cli
        try:
            kef.find_kicad_python = lambda: None
            kicad_oracle.find_kicad_cli = lambda warn=True: None
            st = write_filled_board(src, dst)
        finally:
            kef.find_kicad_python, kicad_oracle.find_kicad_cli = real
        ck('no KiCad: refuses with a REASON, not a crash',
           (not st.ok) and st.reason == 'no_kicad_python', f'{st.reason}')
        ck('no KiCad: the destination is untouched',
           not os.path.exists(dst))

        if kef._no_kicad():
            print("\nSKIP: no KiCad found; arms 3-6 need one.")
            return SKIP_EXIT

        # --- 3: the phantom opens, before and after ------------------------
        nofill = os.path.join(tmp, 'nofill.kicad_pcb')
        _strip_fills(BOARD, nofill)
        with open(nofill, encoding='utf-8', errors='replace') as fh:
            ck('the fixture really starts with no fills (the premise)',
               fh.read().count('(filled_polygon') == 0)
        filled = os.path.join(tmp, 'filled.kicad_pcb')
        st = write_filled_board(nofill, filled, verbose=True)
        ck('the fill runs', st.ok, f'{st.reason} {st.detail}')
        n = 0
        if os.path.isfile(filled):
            with open(filled, encoding='utf-8', errors='replace') as fh:
                n = fh.read().count('(filled_polygon')
        ck('the filled board carries filled_polygon blocks', n > 0, f'{n}')

        from fill_for_delivery import _unconnected
        before, after = _unconnected(nofill), _unconnected(filled)
        if before is None or after is None:
            print("  (kicad-cli unavailable: skipping the unconnected delta)")
        else:
            ck('filling REMOVES phantom opens (unconnected drops)',
               after < before, f'{before} -> {after}')

        # --- 4/5: the .kicad_pro trap --------------------------------------
        # Author a project with a non-Default class beside the input, then
        # check the CLI carries it and refuses if it ever goes missing.
        pro_src = os.path.splitext(nofill)[0] + '.kicad_pro'
        with open(pro_src, 'w', encoding='utf-8') as fh:
            json.dump({'net_settings': {'classes': [
                {'name': 'Default', 'clearance': 0.2},
                {'name': 'HighSpeed', 'clearance': 0.15}]}}, fh)
        out2 = os.path.join(tmp, 'delivered.kicad_pcb')
        r = check([sys.executable, tool('fill_for_delivery.py'),
                   nofill, '-o', out2], accept=True, timeout=900)
        ck('the CLI succeeds on a board with a project', r.returncode == 0)
        got = _classes(out2)
        ck('every net class survived the fill',
           got is not None and {'Default', 'HighSpeed'} <= got, f'{got}')
        ck('the CLI reported the unconnected delta',
           'unconnected (no --refill-zones)' in (r.stdout or ''))
        # ...and the destination project is the INPUT's, byte for byte. The
        # class-set check alone is nearly true by construction (the fill runs
        # on a staged copy in a temp dir, so it CANNOT reach this file) --
        # this says the delivered board is graded against the rules it came
        # with, which is the property that actually matters.
        with open(pro_src, encoding='utf-8') as _a:
            _want_pro = _a.read()
        with open(os.path.splitext(out2)[0] + '.kicad_pro',
                  encoding='utf-8') as _b:
            _got_pro = _b.read()
        ck('the destination project is the input project verbatim',
           _want_pro == _got_pro)

        # --- 5: the refusal arm, which had no arm at all ------------------
        # Simulate the trap actually firing: the delivered project comes back
        # missing a class. The CLI must exit 1 and leave NOTHING behind --
        # board and siblings -- because a board graded against rules it no
        # longer carries is worse than no board.
        out3 = os.path.join(tmp, 'lossy.kicad_pcb')
        drop = os.path.join(tmp, 'drop_class.py')
        _lines = [
            "import os, sys",
            "sys.argv = ['fill_for_delivery.py', %r, '-o', %r]" % (nofill, out3),
            "sys.path.insert(0, %r)" % os.path.join(ROOT_DIR, 'py_tools'),
            "import fill_for_delivery as F",
            "_real = F._netclass_names",
            "def _fake(p):",
            "    n = _real(p)",
            "    if n and os.path.abspath(p) == os.path.abspath(%r):" % out3,
            "        return {'Default'}",
            "    return n",
            "F._netclass_names = _fake",
            "sys.exit(F.main())",
        ]
        with open(drop, 'w', encoding='utf-8') as fh:
            fh.write(chr(10).join(_lines) + chr(10))
        r3 = check([sys.executable, drop], code=1, timeout=900,
                   refuse='REFUSING')
        ck('the refusal leaves no board behind', not os.path.exists(out3))
        ck('the refusal leaves no orphan project behind',
           not os.path.exists(os.path.splitext(out3)[0] + '.kicad_pro'))

        # --- 6: the .kicad_dru is staged with the board (#1494) ----------
        dru_in = os.path.join(tmp, 'dru', 'in.kicad_pcb')
        os.makedirs(os.path.dirname(dru_in))
        from copy_board import copy_board
        copy_board(os.path.join(ROOT_DIR, 'kicad_files', 'flat_hierarchy.kicad_pcb'),
                   dru_in)
        with open(os.path.splitext(dru_in)[0] + '.kicad_dru', 'w') as fh:
            fh.write("(version 1)\n(rule \"pour_gap\"\n"
                     "  (condition \"A.Type == 'Zone' || B.Type == 'Zone'\")\n"
                     "  (constraint clearance (min 0.8mm)))\n")
        dru_out = os.path.join(tmp, 'dru', 'out.kicad_pcb')
        r6 = check([sys.executable, tool('fill_for_delivery.py'), dru_in, '-o', dru_out],
                   accept=True, timeout=900)
        ck('the CLI fills a board carrying a .kicad_dru', r6.returncode == 0)
        n6 = _rule_errors(dru_out, 'pour_gap') if os.path.isfile(dru_out) else None
        if n6 is None:
            print("  (kicad-cli unavailable: skipping the .kicad_dru grade)")
        else:
            ck("the delivered pour honours the .kicad_dru's 0.8 mm zone rule",
               n6 == 0, f'{n6} pour_gap error(s)')

        # --- the same-file guard -------------------------------------------
        r4 = check([sys.executable, tool('fill_for_delivery.py'),
                    nofill, '-o', nofill], code=1, timeout=300,
                   refuse='names the input file')
        ck('filling onto the input refuses instead of raising',
           'SameFileError' not in (r4.stdout or '') + (r4.stderr or ''))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print(f"\n{'FAILED: ' + ', '.join(fails) if fails else 'ALL PASS'}")
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
