# RF test board

Unrouted 4-layer example for `route_rf.py`. About 60 x 40 mm,
1.6 mm FR4, L1 signal, L2/L3 GND, L4 relay drive and the VHF hop.

Net classes `RF_450M` and `RF_144M` (`RF_vhf_*` -> 144 MHz, other `RF_*` -> 450 MHz).

UHF (450 MHz): J1 `RF_in` -> K1 -> through-line `RF_thru` or 6 dB pi (`RF_att` /
`RF_att_out`) -> K2 -> LC LPF inside shield can SH1 (`RF_lpf`) -> J2 `RF_out`.

VHF (144 MHz): J3 `RF_vhf_in` -> R0 -> J4 `RF_vhf_out`. Route L1 to L4 and back
so the hop crosses the UHF path.

K1/K2 are G6K-2F-Y style DPDT relays with NPN drivers, base pulldowns and
flyback diodes. Control and 5 V on header J5.

The Laird BMI-S-102 shield footprint (and its 3D model) is in the project-local
library `rf_test_board.pretty`.

```bash
# Opt-in RF step (not wired into autoroute.py in this PR):
python3 py_router/route_rf.py kicad_files/rf_test_board/rf_test_board.kicad_pcb rf_out.kicad_pcb
python3 py_router/route_rf.py kicad_files/rf_test_board/rf_test_board.kicad_pcb rf_out.kicad_pcb
python3 py_router/route_rf.py kicad_files/rf_test_board/rf_test_board.kicad_pcb rf_out.kicad_pcb --material ro4350b
```

`--material` overlays a laminate Dk (FR-4, Rogers RO4350B, Taconic TLX,
Isola FR408HR, RT/duroid 5880, RO3003, RO4003C, Aluminum Nitride) without
rewriting the board stackup. Default is the stackup as written.
