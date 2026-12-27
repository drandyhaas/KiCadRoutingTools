#!/usr/bin/env python3
"""Unit coverage for extract_diff_pair_base() net-name parsing (net_queries).

Locks the supported diff-pair naming conventions AND the issue #192 fix: a
literal `_t_`/`_c_` *infix* (a section/channel letter like TARGET_C_SENSE) must
not be misread as DDR true/complement when the name carries a real +/- or _P/_N
polarity suffix.

    python3 tests/test_diff_pair_detection.py
"""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_router'))  # #522
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'py_tools'))  # #522

from net_queries import (_kicad_pairs, _route_diff_pairs, extract_diff_pair_base,
                         near_miss_diff_pairs, near_miss_text)


# (p_name, n_name) pairs that MUST resolve to the same base + style and opposite
# polarity. Covers every convention the function advertises, plus the #192 cases.
PAIRS = [
    # DDR true/complement
    ("CK_t", "CK_c"),
    ("DQS0_t_A", "DQS0_c_A"),
    ("CK_T0", "CK_C0"),
    # LVDS _P/_N
    ("LVDS_TX_P", "LVDS_TX_N"),
    ("D_P", "D_N"),
    # SerDes / PCIe P/N (no underscore)
    ("TXP", "TXN"),
    ("SSRXP", "SSRXN"),
    # indexed P/N
    ("FE_CLK_P0", "FE_CLK_N0"),
    # issue #1456: -P/-N and .P/.N
    ("/TOP/digital interface/ADC_MISO-P", "/TOP/digital interface/ADC_MISO-N"),
    ("CLK.P", "CLK.N"),
    ("Net-(U1-CLK-P)", "Net-(U1-CLK-N)"),
    # USB
    ("USB_DP", "USB_DM"),
    ("USB_DP", "USB_DN"),
    ("DPLUS", "DMINUS"),
    # +/- suffix
    ("AUX_SENSE+", "AUX_SENSE-"),
    # issue #192: _C_/_T_ infix + polarity suffix must pair (not DDR-misread)
    ("TARGET_C_SENSE+", "TARGET_C_SENSE-"),
    ("FOO_T_BAR+", "FOO_T_BAR-"),
    ("ADC_C_OUT+", "ADC_C_OUT-"),
    ("TARGET_C_SENSE_P", "TARGET_C_SENSE_N"),
    # issue #290: +/- with a suffix after the sign (dilemma split-keyboard USB)
    ("/D+_L", "/D-_L"),
    ("USB_D+_R", "USB_D-_R"),
]

# Names that are NOT diff-pair halves -> None
NON_PAIRS = ["GND", "VCC", "CLK", "Net-(R1-Pad1)", "+3V3", "",
             # ordinary hyphenation is not polarity (issue #290 stays narrow:
             # only an underscore-led suffix after the sign qualifies)
             "3V3-MCU", "+3V3_AUX",
             # #1456: the ref-pin '-' of an auto-name is not a polarity separator
             "Net-(U1-P)", "Net-(U1-N)"]

# Names that read as one pair but that route_diff or KiCad's MatchDpSuffix
# misses: (p, n, route_diff pairs them, KiCad pairs them, the rename offered).
NEAR_MISSES = [
    ("/mcu/USB_DP_MCU", "/mcu/USB_DM_MCU", False, False,
     {"/mcu/USB_DP_MCU": "/mcu/USB_MCU_DP", "/mcu/USB_DM_MCU": "/mcu/USB_MCU_DN"}),
    ("USB_D+_MCU", "USB_D-_MCU", True, False,
     {"USB_D+_MCU": "USB_MCU_D+", "USB_D-_MCU": "USB_MCU_D-"}),
    ("LVDS_P_CLK", "LVDS_N_CLK", False, False,
     {"LVDS_P_CLK": "LVDS_CLK_P", "LVDS_N_CLK": "LVDS_CLK_N"}),
    ("TX_P_0", "TX_N_0", False, True, {"TX_P_0": "TX_0_P", "TX_N_0": "TX_0_N"}),
    ("clk_p", "clk_n", False, False, {"clk_p": "clk_P", "clk_n": "clk_N"}),
    ("USB_DP", "USB_DM", True, False, {"USB_DM": "USB_DN"}),
]


def board_text(pins, apart=10.0):
    """A board whose part U1 has a pin for each (function or None, net) of `pins`,
    0.5 mm from the next, and a pad of the same net `apart` mm below it on J1"""
    nets = {net: k for k, net in enumerate(dict.fromkeys(net for _f, net in pins), 1)}
    pad = lambda k, y, net, f: (                                                 # noqa: E731
        f'  (pad "{k + 1}" smd rect (at {k * 0.5} {y}) (size 0.3 0.3) (layers "F.Cu")\n'
        f'   (net {nets[net]} "{net}")' + (f' (pinfunction "{f}")' if f else '') + ')\n')
    part = lambda ref, y, pads: (                                                # noqa: E731
        f' (footprint "t:{ref}" (layer "F.Cu") (at 5 {5 + y}) (property "Reference" "{ref}")\n{pads} )\n')
    return ('(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6))\n'
            ' (layers (0 "F.Cu" signal) (2 "B.Cu" signal) (25 "Edge.Cuts" user))\n (net 0 "")\n'
            + ''.join(f' (net {i} "{net}")\n' for net, i in nets.items())
            + part('U1', 0, ''.join(pad(k, 0, net, f) for k, (f, net) in enumerate(pins)))
            + part('J1', apart, ''.join(pad(k, 0, net, None) for k, (_f, net) in enumerate(pins)))
            + f' (gr_rect (start 0 0) (end {10 + len(pins)} {apart + 10}) (stroke (width 0.1)) (layer "Edge.Cuts"))\n)\n')


def board_of(pins, apart=10.0):
    from kicad_parser import parse_kicad_pcb
    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, 'b.kicad_pcb')
        with open(path, 'w', encoding='utf-8') as f:
            f.write(board_text(pins, apart))
        return parse_kicad_pcb(path)


def run_near_misses():
    fails = []
    # What route_diff.py pairs, whether KiCad does or not, needs no warning.
    misses = lambda *names: near_miss_diff_pairs(board_of(                       # noqa: E731
        [(f, net) for f, net in zip(('DP', 'DN', None), names)]))
    for p, n, route_diff, kicad, rename in NEAR_MISSES:
        if (_route_diff_pairs(p, n), _kicad_pairs(p, n)) != (route_diff, kicad):
            fails.append(f"{p}/{n}: not paired by the two rules as the table says")
        got = misses(p, n, "GND")
        want = [] if route_diff else [{'p': p, 'n': n, 'at': ('U1', 'DP', 'DN'), 'rename': rename}]
        if got != want:
            fails.append(f"{p}/{n}: {got} != {want}")
    # A rename that would take an existing name is not offered.
    got = misses("A_P_X", "A_N_X", "A_X_P")
    if [m['rename'] for m in got] != [{}] or 'labelled' in near_miss_text(got[0]):
        fails.append(f"A_P_X/A_N_X beside A_X_P: {got}")
    for names in [*PAIRS, ("/power/CHG_N", "GND"), ("Net-(U1-DP)", "Net-(U1-DM)")]:
        if misses(*names):
            fails.append(f"{names}: {misses(*names)}")
    if fails:
        print(f"FAIL near misses ({len(fails)}):")
        for f in fails:
            print("  -", f)
        return False
    print(f"PASS: {len(NEAR_MISSES)} near-miss pairs")
    return True


def run():
    fails = []
    for p_name, n_name in PAIRS:
        p = extract_diff_pair_base(p_name)
        n = extract_diff_pair_base(n_name)
        if p is None or n is None:
            fails.append(f"{p_name}/{n_name}: not detected (p={p}, n={n})")
            continue
        (bp, posp, sp), (bn, posn, sn) = p, n
        if bp != bn:
            fails.append(f"{p_name}/{n_name}: base mismatch {bp!r} != {bn!r}")
        if sp != sn:
            fails.append(f"{p_name}/{n_name}: style mismatch {sp!r} != {sn!r}")
        if not (posp and not posn):
            fails.append(f"{p_name}/{n_name}: polarity wrong (p_pos={posp}, n_pos={posn})")

    for nm in NON_PAIRS:
        r = extract_diff_pair_base(nm)
        if r is not None:
            fails.append(f"{nm!r}: expected None, got {r}")

    if fails:
        print(f"FAIL ({len(fails)}):")
        for f in fails:
            print("  -", f)
        return False
    print(f"PASS: {len(PAIRS)} pairs + {len(NON_PAIRS)} non-pairs")
    return True


if __name__ == "__main__":
    sys.exit(0 if all([run(), run_near_misses()]) else 1)
