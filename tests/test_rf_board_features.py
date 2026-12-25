#!/usr/bin/env python3
"""KiCad RF feature extraction against the published definitions."""
from __future__ import annotations

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
from run_utils import check  # noqa: E402
import rf_board_features as F  # noqa: E402

FAILS = []


def expect(cond, what):
    print(('  ok   ' if cond else '  FAIL ') + what)
    if not cond:
        FAILS.append(what)


def test_z_proxy_not_campaign_constant():
    print('microstrip Z proxy')
    z = F.z_proxy(0.3)
    expect(abs(z - 107.39371654498635) < 1e-6,
           f'0.3 mm width is about 107.39 ohm, got {z}')
    expect(abs(z - 50.0) > 1.0, 'not the campaign 50 ohm constant')


def test_band_table():
    print('band table')
    expect(F.band_key('2.4 GHz') == 'UHF', '2.4 GHz maps to UHF')
    expect(F.band_key('VHF') == 'VHF', 'VHF')
    expect(F.band_key('VHF+UHF') == 'VHF+UHF', 'VHF+UHF')
    unset = F.band_features(None)
    expect(all(v is None for v in unset.values()), 'absent band stays null')
    vhf = F.band_features('VHF')
    expect(vhf['band_covers_145'] == 1.0, 'VHF covers 145')
    expect(vhf['band_covers_870'] == 0.0, 'VHF does not cover 870')
    expect(abs(vhf['abs_S11_ideal_145'] - 0.68287054869476) < 1e-12,
           'VHF ideal S11 at 145')


def test_component_place_rotation_and_rf_path():
    print('component placement, rotation, and RF path')
    from kicad_parser import parse_kicad_pcb
    from rf_board_features import features_from_board
    board = os.path.join(ROOT, 'kicad_files', 'rf_test_board',
                         'rf_test_board.kicad_pcb')
    pcb = parse_kicad_pcb(board)
    feat = features_from_board(pcb)
    expect(feat.get('comp_place_missing') == 0.0, 'placement is present')
    expect(feat.get('comp_n', 0) > 0, 'board component count')
    expect(feat.get('comp_rf_n', 0) > 0, 'RF-path component count')
    expect(feat.get('comp_rf_path_missing') == 0.0, 'RF path is present')
    expect(feat.get('comp_rot_nonzero_frac', 0) > 0, 'some parts are rotated')
    x0 = feat['comp_x_mean']
    rot0 = feat['comp_rot_abs_mean']
    moved = next(iter(pcb.footprints.values()))
    moved.x += 10.0
    moved.rotation = (moved.rotation + 90.0) % 360.0
    feat2 = features_from_board(pcb)
    expect(abs(feat2['comp_x_mean'] - x0) > 1e-6, 'a move changes placement x')
    expect(abs(feat2['comp_rot_abs_mean'] - rot0) > 1e-6,
           'a rotation change changes the rotation feature')


def test_cli_help():
    print('extract_rf_features.py --help')
    r = check([sys.executable, os.path.join(ROOT, 'py_router',
                                            'extract_rf_features.py'),
               '--help'], accept=True)
    expect('--out-dir' in r.stdout, 'help mentions --out-dir')
    expect('--band' in r.stdout, 'help mentions --band')


def main():
    test_z_proxy_not_campaign_constant()
    test_band_table()
    test_component_place_rotation_and_rf_path()
    test_cli_help()
    if FAILS:
        print(f'{len(FAILS)} failure(s)')
        return 1
    print('all passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
