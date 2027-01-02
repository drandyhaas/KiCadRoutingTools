#!/usr/bin/env python3
"""#910: the opt-in delivery fill, and the trap it must not re-open.

A routed board ships zone OUTLINES with no `(filled_polygon ...)`. Opened in
KiCad before a refill -- or graded by `kicad-cli pcb drc` WITHOUT
`--refill-zones` -- it reports plane-net opens that are not real.

Invariants gated here:
  1. `write_filled_board` REFUSES with a reason where the pours cannot be
     filled, and leaves the destination untouched.
  2. On a real zoned board it produces `filled_polygon` blocks, without a
     KiCad too, and the
     unconnected count read WITHOUT `--refill-zones` drops -- the phantom
     opens the step exists to remove. Measured on
     lvds_converter_dualclk_gnd with its fills stripped: 54 -> 42.
  3. The fills are all that changes in the board's text, and the sibling
     `.kicad_pro` is the input's, every net class in it.
  4. The fill honours the board's `.kicad_dru` (#1494): a custom rule above
     the class clearance (copper 0.8 mm from any zone): the check grades the
     delivered pour clean against it. Filled without the rule,
     flat_hierarchy's pour shipped 202 pad-to-zone errors against it.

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
import kicad_exact_fill
from kicad_exact_fill import write_filled_board
from kicad_parser import find_matching_paren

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
    from kicad_oracle import find_kicad_cli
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
        # --- 1: the refusal path -------------------------------------------
        import kicad_oracle
        src = os.path.join(tmp, 'in.kicad_pcb')
        shutil.copyfile(BOARD, src)
        dst = os.path.join(tmp, 'out_refused.kicad_pcb')

        def no(*_a, **_k):
            raise RuntimeError('pour 0: the edge is open')
        real, kicad_exact_fill.filled = kicad_exact_fill.filled, no
        try:
            st = write_filled_board(src, dst)
        finally:
            kicad_exact_fill.filled = real
        ck('pours that cannot be filled: refuses with a REASON, not a crash',
           not st.ok and st.reason == 'refill_failed' and 'the edge is open' in st.detail, f'{st}')
        ck('...and the destination is untouched', not os.path.exists(dst))

        # --- 2: the phantom opens, before and after ------------------------
        nofill = os.path.join(tmp, 'nofill.kicad_pcb')
        _strip_fills(BOARD, nofill)
        with open(nofill, encoding='utf-8', errors='replace') as fh:
            ck('the fixture really starts with no fills (the premise)',
               fh.read().count('(filled_polygon') == 0)
        filled = os.path.join(tmp, 'filled.kicad_pcb')
        cli, kicad_oracle.find_kicad_cli = kicad_oracle.find_kicad_cli, lambda warn=True: None
        try:
            st = write_filled_board(nofill, filled, verbose=True)
        finally:
            kicad_oracle.find_kicad_cli = cli
        ck('the fill runs, without a KiCad', st.ok, f'{st.reason} {st.detail}')
        n = 0
        if os.path.isfile(filled):
            with open(filled, encoding='utf-8', errors='replace') as fh:
                n = fh.read().count('(filled_polygon')
        ck('the filled board carries filled_polygon blocks', n > 0, f'{n}')

        from fill_for_delivery import _unconnected
        before, after = _unconnected(nofill), _unconnected(filled)
        ck('filling REMOVES phantom opens (unconnected drops)',
           None not in (before, after) and after < before, f'{before} -> {after}')
        bare = lambda p: ''.join(kicad_exact_fill._without_fills(open(p, encoding='utf-8').read()).split())     # noqa: E731
        ck('the fills are all that changed in the text', bare(filled) == bare(nofill))

        # --- 3: the project beside it --------------------------------------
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
        # ...and the destination project is the INPUT's, byte for byte: the
        # delivered board is graded against the rules it came with
        with open(pro_src, encoding='utf-8') as _a:
            _want_pro = _a.read()
        with open(os.path.splitext(out2)[0] + '.kicad_pro',
                  encoding='utf-8') as _b:
            _got_pro = _b.read()
        ck('the destination project is the input project verbatim',
           _want_pro == _got_pro)

        # --- 4: the .kicad_dru holds for the fill (#1494) ------------------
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
