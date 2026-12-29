#!/usr/bin/env python3
"""Assemble a corpus set from candidates/curation.json:
  - copy each source .kicad_pcb into sources/github_setN/<slug>.kicad_pcb
  - try to fetch the sibling .kicad_pro from the repo (best effort)
  - write manifest_setN.json (pre-existing entries preserved + new)
  - regenerate fetch_setN.py and prep_setN.sh with a full MAP array
Run with plain python3 (the prep step itself uses KiCad's python separately).

`set` in curation.json is the set's NAME, so any set works -- "set26", and the
extreme sets "set3monster" too, not just an integer.

Re-running is idempotent: a pre-existing manifest entry survives unless the new
curation re-adds the same `short_name`. (This used to be "keep entries WITHOUT a
short_name", which was really a stand-in for set4's one hand-written board and
would have silently dropped every entry in an already-populated set.)
A pre-existing entry with NO short_name is refused by name before anything is
written (#2108): the regenerated prep MAP could give it no row. The hand-written
prep scripts whose manifests carry no short_name at all are therefore never
overwritten by a curation that adds to their set."""
import argparse, json, os, re, shutil, subprocess, sys
from pathlib import Path

# It takes no arguments and writes the corpus as soon as it runs; parsing
# them makes `--help` print this docstring instead of doing the work.
argparse.ArgumentParser(description=__doc__,
                        formatter_class=argparse.RawDescriptionHelpFormatter).parse_args()

STRESS = Path(os.environ.get("STRESS_DIR", str(Path.home() / "Documents/kicad_stress_test")))
CAND = STRESS / "sources/candidates"
# This script's own directory IS tests/stress -- never a hardcoded home dir.
STRESS_TESTS = Path(__file__).resolve().parent
cur = json.load(open(CAND / "curation.json"))

TIER_PKG = {"easy": "2-layer,MCU", "medium": "4-layer,USB,MCU", "hard": "BGA,FPGA/SoC,high-speed",
            "monster": "BGA/SoC,high-speed,high-layer"}

# What a set IS, carried into the generated fetch_setN.py docstring. Without this
# the generator overwrites any hand-written description every time it re-runs.
SET_BLURB = {
    "set28": (
        "set28 began as the hwidvorakinfo (Daniel Dvorak) batch -- a single-designer\n"
        "survey of that author's 22 public repos, of which only 3 ship a\n"
        ".kicad_pcb at all (the rest are firmware-only STM32 Eclipse projects).\n"
        "BEASTH7_01 was rejected by validate_candidate.py as pre-KiCad-6 format\n"
        "(20171130, ships a v5 .pro rather than a .kicad_pro), leaving two:\n"
        "a 2 GHz active scope probe (RF/analog, few nets but tight geometry) and\n"
        "a 218-footprint smart agricultural switch (mains-side power + MCU).\n"
        "\n"
        "mez_rx joined later from a DIFFERENT source: a user-submitted board\n"
        "attached to issue #614 by ughstudios (Daniel Gleason), who reported the\n"
        "router could not complete it. It is the first ARCHIVE-sourced entry\n"
        "(a .zip attachment, not a raw repo URL -- see archive_url/archive_member)\n"
        "and the corpus's hardest board to date: 8 layers, a 400-ball 0.8mm-pitch\n"
        "FPGA, a real .kicad_dru DFM ruleset, and 91.1% completion against a\n"
        "corpus median of 100%. It has NEVER been human-routed, so boards_set28/\n"
        "mez_rx.kicad_pcb is a DEGENERATE reference (0 segments/0 vias):\n"
        "compare_to_original and the DRC-delta-vs-original are meaningless for it.\n"
        "\n"
        "storm_tracker (solderable/storm-tracker-hardware) joined 2026-08-13 at\n"
        "Andy's request: a 4-layer 36.5x69mm ESP32-C6-MINI-1U lightning detector\n"
        "(AS3935 + 1.54\" e-paper over a 24-pin 0.5mm FFC, USB-C, battery charger).\n"
        "Small but dense -- 342 vias in 2500mm2, a 0.13mm fab floor -- and one of\n"
        "only two corpus boards with a real .kicad_dru; unlike mez_rx's DFM\n"
        "ruleset, its single rule is CONDITIONED on a netclass\n"
        "(A.NetClass == '90R_DP' && B.NetName == 'GND'), and its USB pair is\n"
        "netclass-assigned by PATTERN (*USB_D* -> 90R_DP). Fully human-routed, so\n"
        "unlike mez_rx it is a usable compare_to_original reference.\n"
        "\n"
        "rein_r1 (rein-baremetal/REIN_R1_KiCad) joined 2026-10-09 at Andy's\n"
        "request: a 4-layer 92x56mm dual-MCU dev board -- two RP2040s, each with its\n"
        "own QSPI flash, plus an ESP32-S3-WROOM-1, a 4-port USB hub, USB-PD and a Pi\n"
        "HAT socket -- with 177 footprints placed on BOTH sides (79 on B.Cu).\n"
        "validate_candidate PASS (tier hard); dedupe best 0.093 (set11's\n"
        "ergosnm_trackball) against 477 corpus boards, with no shared symbol UUIDs.\n"
        "The repo publishes it placed but not finished (\"Routing: In Progress\"):\n"
        "its copper leaves 27 nets unrouted and 17 broken, so like mez_rx its\n"
        "reference is not a human benchmark -- a partial one rather than an empty one.\n"
        "\n"
        "Twelve boards joined 2026-10-25 from Infinionist's placement A/B list\n"
        "(KRT discussion #118): timiq_rf, reform_kintex_som, reform_rk3588_som,\n"
        "prusa_buddy_mini, mdior, olimex_rp2350pc, olimex_gatemate_a1_evb,\n"
        "prusa_cw1_controller, vesc_bldc4, yardstickone, tillitis_tkey and\n"
        "pocketbeagle -- shipping products and lab instruments, 4 to 8 layers,\n"
        "50 to 467 footprints. Every raw_url is pinned to the commit they ran.\n"
        "Five (timiq_rf, vesc_bldc4: KiCad 4; prusa_buddy_mini, prusa_cw1_controller,\n"
        "pocketbeagle: KiCad 5) predate the format validate_candidate admits and\n"
        "ship no .kicad_pro; prep_set2's pcbnew load normalises them, and they\n"
        "were validated on a kicad-cli-upgraded copy.\n"
        "\n"
        "blackwing_cm5_payload (nihil-space/blackwing-cm5-payload-v1, design/kicad10)\n"
        "joined 2026-10-31 at Andy's request: the Blackwing CM5 Payload Module, a\n"
        "Raspberry Pi CM5 carrier for a CubeSat platform -- KiCad 10, 6 copper\n"
        "layers, 130 footprints, 116 routable nets, impedance netclasses in its\n"
        ".kicad_pro (90/100/120 ohm differential, 50 ohm single-ended), no\n"
        ".kicad_dru. validate_candidate PASS (tier hard); dedupe best 0.111 (set14's\n"
        "cm5_minima2) against 490 corpus boards. It shares 9 of ~7000 schematic-path\n"
        "and footprint uuids with piecol's CM5_MINIMA boards (set14 cm5_minima2,\n"
        "set11 cm5_minima1): a distinct board that started from that design."
    ),
    "set3monster": (
        "set3monster is the \"extreme / intractable\" monster batch: boards whose\n"
        "size or stackup puts a single route step near (or past) the RUNBOOK 3h/command\n"
        "cap. lora_cubesat_cm (485 nets / 6 layers) was moved here out of set11 for\n"
        "exactly that reason. The rest are 8-14 copper layer Antmicro boards -- the\n"
        "first >8-layer boards in the corpus, admitted once validate_candidate.py's\n"
        "upper layer bound was removed in favour of the `monster` tier.\n"
        "\n"
        "smartprint_h7x (BoltzRnD/SmartPrintCoreH7x) joined 2026-09-13 from the\n"
        "awesome-kicad-projects mining pass. It is monster by PART COUNT, not\n"
        "stackup -- 567 footprints and 383 routable nets on TWO layers, 170x97mm --\n"
        "so it lands here for lora_cubesat_cm's reason rather than the Antmicro\n"
        "boards'. classify() puts any board at fps >= 500 in this tier regardless of\n"
        "layer count, and with no inner layers every net competes for the same two\n"
        "planes (the human routing spent 1506 vias).\n"
        "\n"
        "spartan6_4layer (frontcover/spartan6-4layer) was moved here out of set25\n"
        "on 2026-11-04 for the same reason as lora_cubesat_cm. It is monster by\n"
        "REPLAY TIME, not tier (4 layers, 153 footprints): its recorded chain spends\n"
        "~2.7 h in two route steps, and it was the last board left running in\n"
        "both arms of a sets 1-28 corpus A/B. set25 keeps the other 14."
    ),
    "set29": (
        "set29 is the awesome-kicad-projects mining batch (2026-09-13): the\n"
        "way2pramil/awesome-kicad-projects curated list, 71 distinct project repos,\n"
        "mined end to end. 22 of those repos were ALREADY in the corpus, which is the\n"
        "useful signal about the source -- it overlaps the existing corpus heavily\n"
        "and the remainder is what it adds.\n"
        "\n"
        "Of the 49 new repos, 4 ship no .kicad_pcb at all and 22 are ENTIRELY\n"
        "pre-KiCad-6 (a rescue scan of all 51 alternate boards in those repos found\n"
        "no v6+ revision anywhere in their trees), which validate_candidate.py\n"
        "rejects for having no sibling .kicad_pro. Of the 15 that survived, one\n"
        "(phodina/echo-debug-gen3) failed the >=20 routable-nets floor and one\n"
        "(smartprint_h7x) classified `monster` and went to set3monster -- leaving\n"
        "these 12.\n"
        "\n"
        "A 13th, ButterStick, was dropped as a DUPLICATE that no repo-level check\n"
        "could catch: the awesome list points at the org repo\n"
        "butterstick-fpga/butterstick-hardware, while the corpus already holds the\n"
        "identical board from the author's personal repo gregdavill/butterstick\n"
        "(set2, same hardware/ButterStick_r1.0/ path, and set2's manifest predates\n"
        "the short_name field so a name check would not have seen it either).\n"
        "dedupe_score.py scored it 1.000 against the 443-board pre-addition corpus;\n"
        "the 13 admitted boards scored 0.008 to 0.137 against the same corpus, all\n"
        "well under the 0.30 bar, and 0.078 worst pairwise among themselves.\n"
        "Run dedupe_score BEFORE prepping: once a candidate is in boards_setN/ it\n"
        "matches its own copy and every score reads 1.000.\n"
        "\n"
        "What the set adds beyond board count: THREE boards with a real .kicad_dru\n"
        "(#498), taking the corpus from two to five, and each in a rule dialect the\n"
        "existing two do not use -- piunora's netclass-conditioned diff-pair\n"
        "clearances (90ohm 0.1016mm / 100ohm 0.127mm), amulet_controller's PCBWay DFM\n"
        "set scoped by `(layer outer)` / `(layer inner)`, which is the ONLY corpus\n"
        "board exercising the per-layer clearance path, and twonkie's NEGATIVE\n"
        "edge_clearance (min -1mm) conditioned on `A.insideCourtyard('J1'|'J2')`.\n"
        "Neither mez_rx nor storm_tracker carries a negative constraint, so twonkie\n"
        "and amulet_controller are the first two that do.\n"
        "\n"
        "One claim deliberately NOT made: amulet_controller and usbarmory carry user\n"
        "layer nicknames ('L1 (Sig, PWR)', 'TOP'/'SIGNAL_1'/'GND_POWER_1'), which\n"
        "reads like a novel parser surface and is not one -- they sit ALONGSIDE the\n"
        "canonical F.Cu/In1.Cu names (the 4th token), 35 corpus boards already carry\n"
        "them, and zynq7020_som uses the identical 'L1 (Sig)' style. Measured before\n"
        "writing it down."
    ),
    "set30": (
        "set30 is the dense-parallel-bus batch (2026-09-29): 21 boards whose\n"
        "difficulty is a wide memory or CPU bus rather than a fine-pitch part count --\n"
        "six DDR SoC boards (one LPDDR4, four DDR3, one DDR2), an FMC SDRAM+NAND\n"
        "module, a PCIe x16 backplane, and 14 CPLD/CPU/DRAM boards for retro machines\n"
        "(Amiga, 68000/68030, Mac, Apple II). 15 are 4-layer and 6 are 2-layer.\n"
        "\n"
        "Two-layer DDR does not exist among the open KiCad boards that could be\n"
        "found (every DDR SoC board is 4+ layers), so the six 2-layer members are\n"
        "the densest 2-layer bus boards instead: pistormx_1k2 (32-bit data / 24-bit\n"
        "address through a fine-pitch CPLD), mcd_pcb and computie_68kboard (68000\n"
        "SBCs), and three DRAM boards (a500_2meg_chip_ram, amigaa500dram,\n"
        "macclassicramcard).\n"
        "\n"
        "Candidates came from GitHub topic/code search and web leads, were gated by\n"
        "validate_candidate.py (all 21 PASS), and pinned to the commit they were\n"
        "validated at -- every raw_url here is SHA-pinned so a later push to a\n"
        "branch cannot change the fetched bytes.\n"
        "\n"
        "Dedupe was three-layered. dedupe_score.py against the 456-board corpus\n"
        "scored the admitted boards at most 0.239 (sam9g25 vs set12's\n"
        "allwinner_a13_som: same designer, different SoC and board), and at most\n"
        "0.113 pairwise among the 21, all under the 0.30 bar. A lineage check\n"
        "compared the schematic-symbol UUIDs and footprint uuid/tstamp values that\n"
        "footprints carry, which caught a duplicate the name/footprint score missed\n"
        "(Bogdan8266's copy of the Allwinner H616 devboard, dropped; Kononenko-K's\n"
        "is the one admitted); no admitted board shares lineage with the corpus\n"
        "or with another admitted board. The lineage check is blind to a board with\n"
        "zero symbol UUIDs (pcie_backplane_x16 is one), which is why the score and\n"
        "repo-slug checks also ran. Only one board per repo is admitted where a\n"
        "repo ships several near-identical variants.\n"
        "\n"
        "Four boards ship a .kicad_dru (h616_lpddr4, imx6ulz_4l, sam9g25, cider):\n"
        "h616's per-netclass DDR skew limits, imx6ulz_4l's length-window rules,\n"
        "sam9g25's `(layer outer)` rules conditioned on `A.insideCourtyard`, and\n"
        "cider's JLCPCB 4-layer rule set.\n"
        "\n"
        "c64_250407 joined 2026-10-08 as the public stand-in for issue #1219: a\n"
        "2-layer all-through-hole pinball MPU (a Bally AS-2518-35 recreation, not\n"
        "public) whose owner reported the router's output as spaghetti. It is\n"
        "bwack's Commodore 64 ASSY 250407 replica -- 2 layers, 390x180mm, 227\n"
        "footprints, a multi-drop A0-A15/D0-D7 bus across eight DRAMs and the\n"
        "ROMs, and a routed reference that replicates Commodore's hand-taped\n"
        "artwork (buses horizontal on F.Cu, vertical on B.Cu, 574 vias).\n"
        "validate_candidate PASS (tier hard); dedupe best 0.044 (set12's abn6502)\n"
        "against the 463 corpus boards whose raw_url still resolved (13 now 404,\n"
        "and mez_rx is archive-only), with no shared symbol UUIDs. set30 is now\n"
        "22 boards, 7 of them 2-layer."
    ),
    "set31": (
        "set31 is Koppar's 8-board autorouter benchmark (2026-11-18), from\n"
        "https://koppar.ai/benchmarks/ (\"Autorouter benchmarks, scored by KiCad\";\n"
        "repo Koppar-AI/autorouter-bench, boards/manifest.json): eight professionally\n"
        "routed open-hardware boards, 2-4 layers, 125-997 connections, which six\n"
        "routers (Koppar, Freerouting, tscircuit, KiCad Routing Tools 0.1.9,\n"
        "TraceMaker, Zap!) route from the same placement under a 1200 s cap, scored by\n"
        "kicad-cli 10.0.4: completion = 1 - unconnected/connections, DRC as errors\n"
        "added over the human board.\n"
        "\n"
        "All eight are here. scalenode_cm4 was already in the corpus and moved here\n"
        "from set6 on 2026-11-18 with its recorded chain; the file set6 fetched is\n"
        "byte-identical to the benchmark's pin. rp2040_minimal is admitted although\n"
        "set5's eit_mux was built on it (30 of its 34 symbol ids recur there, dedupe\n"
        "0.312): a different layout.\n"
        "\n"
        "Sources are pinned as the benchmark pins them: the KiCad 10.0.4 demo tag on\n"
        "GitLab, OLIMEX/Antmicro commits on GitHub, and three Raspberry Pi zip archives\n"
        "(two via the Internet Archive, whose live URLs now serve a later revision). The\n"
        "three OLIMEX boards and pico_vga are KiCad 5 files with a legacy .pro and no\n"
        ".kicad_pro (validate_candidate rejects the format; prep_set2's pcbnew load\n"
        "normalises them, as for set28's KiCad 5 boards). The benchmark itself routes\n"
        "under its own rules (boards/rules/<name>.json, which also drops the impedance\n"
        "net classes); this set carries the upstream project as every other set does."
    ),
    "set32": (
        "set32 is the 25-board Zap! comparison set as Koppar re-ran it (2026-11-18),\n"
        "from https://koppar.ai/benchmarks/ (\"25 more public boards\"; repo\n"
        "Koppar-AI/autorouter-bench, boards/manifest-zap25.json): the open-hardware\n"
        "boards Zap! (Mutual Solutions) published its router comparison on\n"
        "(https://zap.mutual.solutions/compare), 2-8 layers, 52-1843 connections, each\n"
        "under its own project rules, scored as fully connected / clean (0 open,\n"
        "0 DRC errors) / no more errors than the human board.\n"
        "\n"
        "All 25 are here. Eight were already in the corpus and moved here on\n"
        "2026-11-18 with their recorded chains, keeping their corpus names: cm4_lvds\n"
        "(from set2monster), cvbs_mipi_bridge and pmod_i3c_sensor (set26),\n"
        "dual_ipex_csi_interposer (set27), hackrf_pro (set1monster), kintex_pcie and\n"
        "xerxes_cm4_blade (set14) and bitaxe_ultra (set1). Each is re-pinned to the\n"
        "benchmark's commit, whose .kicad_pcb and .kicad_pro are byte-identical to\n"
        "the file the old set fetched (bitaxe_ultra's from skot/bitaxe, the benchmark\n"
        "pins BastelPichi's fork). Two above dedupe_score's 0.30 bar\n"
        "are admitted as distinct boards: ecp5_dc_scm (0.412 vs set1monster's\n"
        "artix_dc_scm, Antmicro's shared DC-SCM sheets around a different FPGA; tier\n"
        "monster, kept with its benchmark) and rp2040_devboard (0.418 vs set4's\n"
        "rp2040_dev on net names from Raspberry Pi's design guide, no shared symbol\n"
        "ids, different outline). hackrf_pro is monster-sized too (581 footprints,\n"
        "the reason it sat in set1monster). gmsl_serializer_board is named apart from\n"
        "set2monster's gmsl_serializer, a different Antmicro board. si_test_board\n"
        "has 22 footprints outside its outline upstream and is kept as published. Two\n"
        "boards ship a .kicad_dru (seven, stm32h7_hdmi_sodimm)."
    ),
    "set33": (
        "set33 is PCBWorld-Bench (2026-11-18), the real-board test sets of PCBWorld\n"
        "(LG AI Research, arXiv 2607.05915, github.com/LGAI-Research/PCBWorld), as\n"
        "listed on https://koppar.ai/benchmarks/: D3-A (99 boards, d3a_*) and D3-B\n"
        "(10, d3b_*), the test split of PCBWorld's configs/datasets/d3.json at\n"
        "b3d62f5c, drawn from the PCBench collection (github.com/PCBench/PCBench).\n"
        "All but one are 2-layer, mostly small hobby boards. A board scores only as a\n"
        "clean pass: every connection made and zero DRC errors under its rules, one\n"
        "attempt. Published single-attempt scores (D3-A / D3-B): Koppar 1.000 / 1.000,\n"
        "DeepPCB 0.929 / 0.800, Freerouting 0.75 / 0.64, KiCadRoutingTools 0.74 / 0.20.\n"
        "\n"
        "All 109 are here: none is in the corpus (no PCBench source repo matches a\n"
        "corpus repo, dedupe best 0.21 on generic net names, none shares 3 or more\n"
        "symbol ids with a corpus board).\n"
        "Each is PCBench's processed.kicad_pcb (KiCad 4/5 format, no project file)\n"
        "pinned at PCBench dec3be75, the file PCBWorld's chain starts from. The\n"
        "benchmark then runs that chain (convert_v9, drc_fix_v9, make_guide) to make a\n"
        "'guide' board and project whose rules the referee judges by; this set is the\n"
        "unmodified input. The benchmark contains near-copies of itself, kept so the\n"
        "set matches it: 0001/0002 (an autosave copy), 0048/0051 and 0049/0050\n"
        "(Pimoroni variants) score 1.0 against each other."
    ),
    "set34": (
        "set34 is the first BLIND DRAW (2026-12-28): 40 finished boards from GitHub that\n"
        "nobody here had used, routed once as a test on boards the router was never\n"
        "tuned to, before anybody developed on them.\n"
        "\n"
        "Rules and 168 search words of all fields were written down before the first\n"
        "search and nobody asked how hard a board looks. 16170 repositories found; 7675\n"
        "left that are no fork, changed since 2023, state an open licence and are named\n"
        "nowhere here; the first 2000 in an order given by the seed 20261228 were looked\n"
        "into, and of each one board with a project beside it was drawn by the same seed\n"
        "(1321). Kept were those of KiCad 6 to 10 with 30 parts or 40 nets, a closed\n"
        "outline, at least 95 percent of the joins made by KiCad's own check, and neither\n"
        "the name nor the content (parts and nets, dedupe_score, schematic symbols) of a\n"
        "board of ours. From them the seed drew 15 small boards (under 300 pads on nets),\n"
        "15 middle ones (to 1000) and 10 large ones, at most two an owner; none was\n"
        "swapped.\n"
        "\n"
        "2 to 20 layers, 11 boards with a .kicad_dru. Three are of the monster kind and\n"
        "stay, because a draw is a draw: benchpower (1085 footprints), tdab_eeg_board\n"
        "(616) and pcie_accel_20l_rev03 (20 layers). Every source is pinned to a commit\n"
        "and every licence is the one its repository states (manifest: license).\n"
        "c64_saver2 and e_bike have 19 nets, one under the 20 validate_candidate.py asks\n"
        "for (it passes on every board from set35 on): drawn, they stay."
    ),
    "set35": (
        "set35 is a RESERVE for the blind test, NOT ROUTED YET (drawn 2026-12-28): 36\n"
        "finished boards from GitHub that nobody here had used. One such set a week is\n"
        "routed once, old code against new, before anybody develops on it; until its\n"
        "turn nobody routes it, looks into it or develops on it. When it has had its\n"
        "turn it joins the corpus: write the date here.\n"
        "\n"
        "It is one of the sets drawn from what set34 left over (its own words in\n"
        "fetch_set34.py say how the boards were found and checked; validate_candidate.py\n"
        "passes here on every one). Each of them is a mix by itself: 12 easy, 12 medium\n"
        "and 12 hard boards, told by neutral numbers alone (pads, crossings of the\n"
        "straight joins, the finest pitch, pairs), never by routing; 14 under 300 pads,\n"
        "18 to 1000, 4 above; 2 to 8 layers. 31 of them carry something that at most\n"
        "one board in twenty of ours had: custom rules (10 here), distances of 1 mm and\n"
        "more, a round, long or flexible outline, blind or filled vias, ball arrays of\n"
        "0.5 mm, heavy copper, drawn copper, tracks in arcs or at odd angles, names in\n"
        "another script. Within that the seed 20261228 chose.\n"
        "\n"
        "The boards are as their designers left them, less tracks, vias and pours\n"
        "(prep_set2.py --as-drawn): the true outline, the openings drawn in mask and paste,\n"
        "the margin, guide lines and keep-out areas, the copper layers' types, and screw\n"
        "holes drawn as vias (1 mm drill and more, locked). The sets before set35 were\n"
        "prepared otherwise: never compare the two as if they were alike."
    ),
    "set36": (
        "set36 is a RESERVE for the blind test, NOT ROUTED YET (drawn 2026-12-28): 36\n"
        "finished boards from GitHub that nobody here had used. One such set a week is\n"
        "routed once, old code against new, before anybody develops on it; until its\n"
        "turn nobody routes it, looks into it or develops on it. When it has had its\n"
        "turn it joins the corpus: write the date here.\n"
        "\n"
        "It is one of the sets drawn from what set34 left over (its own words in\n"
        "fetch_set34.py say how the boards were found and checked; validate_candidate.py\n"
        "passes here on every one). Each of them is a mix by itself: 12 easy, 12 medium\n"
        "and 12 hard boards, told by neutral numbers alone (pads, crossings of the\n"
        "straight joins, the finest pitch, pairs), never by routing; 14 under 300 pads,\n"
        "17 to 1000, 5 above; 2 to 8 layers. 31 of them carry something that at most\n"
        "one board in twenty of ours had: custom rules (13 here), distances of 1 mm and\n"
        "more, a round, long or flexible outline, blind or filled vias, ball arrays of\n"
        "0.5 mm, heavy copper, drawn copper, tracks in arcs or at odd angles, names in\n"
        "another script. Within that the seed 20261228 chose.\n"
        "\n"
        "The boards are as their designers left them, less tracks, vias and pours\n"
        "(prep_set2.py --as-drawn): the true outline, the openings drawn in mask and paste,\n"
        "the margin, guide lines and keep-out areas, the copper layers' types, and screw\n"
        "holes drawn as vias (1 mm drill and more, locked). The sets before set35 were\n"
        "prepared otherwise: never compare the two as if they were alike."
    ),
    "set37": (
        "set37 is a RESERVE for the blind test, NOT ROUTED YET (drawn 2026-12-28): 36\n"
        "finished boards from GitHub that nobody here had used. One such set a week is\n"
        "routed once, old code against new, before anybody develops on it; until its\n"
        "turn nobody routes it, looks into it or develops on it. When it has had its\n"
        "turn it joins the corpus: write the date here.\n"
        "\n"
        "It is one of the sets drawn from what set34 left over (its own words in\n"
        "fetch_set34.py say how the boards were found and checked; validate_candidate.py\n"
        "passes here on every one). Each of them is a mix by itself: 12 easy, 12 medium\n"
        "and 12 hard boards, told by neutral numbers alone (pads, crossings of the\n"
        "straight joins, the finest pitch, pairs), never by routing; 14 under 300 pads,\n"
        "17 to 1000, 5 above; 2 to 8 layers. 31 of them carry something that at most\n"
        "one board in twenty of ours had: custom rules (15 here), distances of 1 mm and\n"
        "more, a round, long or flexible outline, blind or filled vias, ball arrays of\n"
        "0.5 mm, heavy copper, drawn copper, tracks in arcs or at odd angles, names in\n"
        "another script. Within that the seed 20261228 chose.\n"
        "\n"
        "The boards are as their designers left them, less tracks, vias and pours\n"
        "(prep_set2.py --as-drawn): the true outline, the openings drawn in mask and paste,\n"
        "the margin, guide lines and keep-out areas, the copper layers' types, and screw\n"
        "holes drawn as vias (1 mm drill and more, locked). The sets before set35 were\n"
        "prepared otherwise: never compare the two as if they were alike."
    ),
    "set38": (
        "set38 is a RESERVE for the blind test, NOT ROUTED YET (drawn 2026-12-28): 36\n"
        "finished boards from GitHub that nobody here had used. One such set a week is\n"
        "routed once, old code against new, before anybody develops on it; until its\n"
        "turn nobody routes it, looks into it or develops on it. When it has had its\n"
        "turn it joins the corpus: write the date here.\n"
        "\n"
        "It is one of the sets drawn from what set34 left over (its own words in\n"
        "fetch_set34.py say how the boards were found and checked; validate_candidate.py\n"
        "passes here on every one). Each of them is a mix by itself: 12 easy, 12 medium\n"
        "and 12 hard boards, told by neutral numbers alone (pads, crossings of the\n"
        "straight joins, the finest pitch, pairs), never by routing; 12 under 300 pads,\n"
        "19 to 1000, 5 above; 2 to 8 layers. 31 of them carry something that at most\n"
        "one board in twenty of ours had: custom rules (14 here), distances of 1 mm and\n"
        "more, a round, long or flexible outline, blind or filled vias, ball arrays of\n"
        "0.5 mm, heavy copper, drawn copper, tracks in arcs or at odd angles, names in\n"
        "another script. Within that the seed 20261228 chose.\n"
        "\n"
        "The boards are as their designers left them, less tracks, vias and pours\n"
        "(prep_set2.py --as-drawn): the true outline, the openings drawn in mask and paste,\n"
        "the margin, guide lines and keep-out areas, the copper layers' types, and screw\n"
        "holes drawn as vias (1 mm drill and more, locked). The sets before set35 were\n"
        "prepared otherwise: never compare the two as if they were alike."
    ),
    "set39": (
        "set39 is a RESERVE for the blind test, NOT ROUTED YET (drawn 2026-12-28): 36\n"
        "finished boards from GitHub that nobody here had used. One such set a week is\n"
        "routed once, old code against new, before anybody develops on it; until its\n"
        "turn nobody routes it, looks into it or develops on it. When it has had its\n"
        "turn it joins the corpus: write the date here.\n"
        "\n"
        "It is one of the sets drawn from what set34 left over (its own words in\n"
        "fetch_set34.py say how the boards were found and checked; validate_candidate.py\n"
        "passes here on every one). Each of them is a mix by itself: 12 easy, 12 medium\n"
        "and 12 hard boards, told by neutral numbers alone (pads, crossings of the\n"
        "straight joins, the finest pitch, pairs), never by routing; 14 under 300 pads,\n"
        "17 to 1000, 5 above; 2 to 8 layers. 31 of them carry something that at most\n"
        "one board in twenty of ours had: custom rules (16 here), distances of 1 mm and\n"
        "more, a round, long or flexible outline, blind or filled vias, ball arrays of\n"
        "0.5 mm, heavy copper, drawn copper, tracks in arcs or at odd angles, names in\n"
        "another script. Within that the seed 20261228 chose.\n"
        "\n"
        "The boards are as their designers left them, less tracks, vias and pours\n"
        "(prep_set2.py --as-drawn): the true outline, the openings drawn in mask and paste,\n"
        "the margin, guide lines and keep-out areas, the copper layers' types, and screw\n"
        "holes drawn as vias (1 mm drill and more, locked). The sets before set35 were\n"
        "prepared otherwise: never compare the two as if they were alike."
    ),
}

def as_drawn(s):
    """From set35 on prep_setN.sh leaves a board as it is but for tracks, vias and pours
    (prep_set2.py --as-drawn). The sets before keep the old way, their recorded runs
    hang on it."""
    m = re.fullmatch(r"set(\d+)", s)
    return " --as-drawn" if m and int(m.group(1)) >= 35 else ""


def fetch_pro(raw_url, dest):
    """Fetch the board's sibling project files from the repo beside the board.

    Both matter: the `.kicad_pro` carries the DRC floor (#441) and the
    `.kicad_dru` the per-layer/conditioned clearance rules (#498), which
    OUTRANK --clearance and which check_drc reads back at grading time. A
    curl --fail 404 can still leave a zero-byte file, which would read as
    "rules present, none defined" -- unlink it. Returns whether the .kicad_pro
    (the one recorded as `has_kicad_pro`) was obtained.
    """
    if not raw_url or not raw_url.endswith(".kicad_pcb"): return False
    got_pro = False
    for ext in (".kicad_pro", ".kicad_dru"):
        out = dest if ext == ".kicad_pro" else dest.with_suffix(ext)
        url = raw_url[:-len(".kicad_pcb")] + ext
        r = subprocess.run(["curl", "-sL", "--fail", url, "-o", str(out)], capture_output=True)
        if r.returncode == 0 and out.exists() and out.stat().st_size > 20:
            got_pro = got_pro or ext == ".kicad_pro"
            continue
        if out.exists(): out.unlink()
    return got_pro


def copy_local_siblings(src_path, src_dir, slug):
    """Copy the candidate's OWN sibling project files into the set's source dir.

    For an ARCHIVE-sourced board (a .zip attached to a GitHub issue) there is no
    raw .kicad_pcb URL to derive a sibling .kicad_pro from, so fetch_pro cannot
    work -- but the archive already carried the siblings next to the board. Take
    them from there. `.kicad_dru` matters as much as `.kicad_pro` here (#498:
    per-layer clearance lives in the dru and OUTRANKS --clearance), and
    prep_set2.py copies both onward to the routed + stripped outputs.
    """
    got = {}
    for ext in (".kicad_pro", ".kicad_dru"):
        sib = os.path.splitext(str(src_path))[0] + ext
        if os.path.exists(sib):
            shutil.copy(sib, src_dir / f"{slug}{ext}")
            got[ext] = True
    return got.get(".kicad_pro", False)

by_set = {}
for b in cur: by_set.setdefault(str(b["set"]), []).append(b)

# The prep MAP regenerated below names each board by its manifest `short_name`
# (the name its recorded chain uses). A pre-existing entry with none would get
# no row: fetch_setN.py still downloads it, prep never strips it, and its chain
# has no input board (#2108). Refuse before anything is written, naming every
# such entry -- the fix is to give it its short_name, never to guess one.
nameless = []
for s in sorted(by_set):
    prev = STRESS_TESTS / f"manifest_{s}.json"
    if prev.exists():
        nameless += [f"{s}: {e.get('file', '?')}" for e in json.load(open(prev))
                     if not e.get("short_name")]
if nameless:
    print("assemble_corpus: REFUSED -- manifest entries with no \"short_name\" would "
          "get no row in the regenerated prep MAP and never be prepped:", file=sys.stderr)
    for n in nameless:
        print(f"  {n}", file=sys.stderr)
    print("Add each entry's \"short_name\" (the board name of its prep row / "
          "recorded chain) and re-run. Nothing was written.", file=sys.stderr)
    sys.exit(2)

for s in sorted(by_set):
    src_dir = STRESS / f"sources/github_{s}"
    src_dir.mkdir(parents=True, exist_ok=True)
    manifest = []
    # Preserve any board already curated into this set that we are NOT re-adding.
    incoming = {b["name"] for b in by_set[s]}
    prev = STRESS_TESTS / f"manifest_{s}.json"
    if prev.exists():
        manifest.extend([e for e in json.load(open(prev))
                         if e.get("short_name") not in incoming])
    mapping = []  # (short_name, filename_fragment) for prep MAP
    pros = 0
    for b in sorted(by_set[s], key=lambda x: (x["tier"], x["name"])):
        slug = b["slug"]
        fn = f"{slug}.kicad_pcb"
        dst = src_dir / fn
        src_path = b["src"] if os.path.isabs(b["src"]) else str(CAND / b["src"])
        shutil.copy(src_path, dst)
        if b.get("archive_url"):
            got_pro = copy_local_siblings(src_path, src_dir, slug)
        else:
            got_pro = fetch_pro(b["raw_url"], src_dir / f"{slug}.kicad_pro")
        pros += 1 if got_pro else 0
        manifest.append({
            "set": s, "repo": b["repo"], "path": b["path"], "branch": b.get("branch", "main"),
            "file": fn, "raw_url": b["raw_url"], "github_url": b["github_url"],
            # Archive-sourced board (e.g. a .zip attached to a GitHub issue):
            # fetch_setN.py downloads the archive and extracts these members.
            "archive_url": b.get("archive_url", ""),
            "archive_member": b.get("archive_member", ""),
            "size_kb": dst.stat().st_size // 1024, "layers_est": b["layers"],
            "footprints": b["footprints"], "routable_nets": b["routable_nets"],
            "max_pads": b.get("max_pads"), "kicad_version": b.get("kicad_version"),
            "has_kicad_pro": got_pro,
            "tier": b["tier"], "packages": TIER_PKG.get(b["tier"], "?"),
            "lane": b.get("lane", ""),
            "license": b.get("license", "see repo"), "short_name": b["name"], "note": b["note"] or b["repo"],
        })
        mapping.append((b["name"], slug))
    json.dump(manifest, open(STRESS_TESTS / f"manifest_{s}.json", "w"), indent=2)
    # regenerate prep_setN.sh with the MAP. The MAP covers the WHOLE manifest, not
    # just this run's additions -- fetch_setN.py downloads every manifest entry, so
    # a MAP of only the new boards would leave the pre-existing ones un-prepped on
    # a from-scratch rebuild.
    known = {n for n, _ in mapping}
    for e in manifest:
        sn = e.get("short_name")
        if sn and sn not in known:
            mapping.append((sn, Path(e["file"]).stem))
    mapping.sort()
    map_lines = "\n".join(f'  "{n}|{frag}"' for n, frag in mapping)
    prep = f"""#!/bin/bash
# Normalize+strip every {s} board (one pcbnew process each, segfault-safe).
# Reuses prep_set2.py (generic: <src> <routed_dst> <stripped_dst>).
#   stripped, unrouted boards -> boards_unrouted_{s}/
#   normalized routed reference + .kicad_pro -> boards_{s}/
# Auto-generated by assemble_corpus.py. Sources are modern KiCad (v6+).
set -u
SELF="$(cd "$(dirname "${{BASH_SOURCE[0]}}")" && pwd)"
STRESS="${{STRESS_DIR:-$HOME/Documents/kicad_stress_test}}"
SRC="$STRESS/sources/github_{s}"
KPY="${{KICAD_PYTHON:-/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3}}"
PREP="$SELF/prep_set2.py"
mkdir -p "$STRESS/boards_unrouted_{s}" "$STRESS/boards_{s}"

# short-name | source-filename-fragment (unique within github_{s}/)
MAP=(
{map_lines}
)

for entry in "${{MAP[@]}}"; do
  IFS='|' read -r name frag <<< "$entry"
  srcfile=$(find "$SRC" -maxdepth 1 -name '*.kicad_pcb' -name "*${{frag}}*" | head -1)
  if [ -z "$srcfile" ]; then echo "MISS $name (frag '$frag')"; continue; fi
  echo "== $name <- $(basename "$srcfile")"
  "$KPY" "$PREP" "$srcfile" "$STRESS/boards_{s}/$name.kicad_pcb" \\
         "$STRESS/boards_unrouted_{s}/$name.kicad_pcb"{as_drawn(s)} 2>/dev/null || echo "  FAIL $name"
  profile="${{srcfile%.kicad_pcb}}.kicad_pro"
  [ -f "$profile" ] && cp "$profile" "$STRESS/boards_{s}/$name.kicad_pro"
done
echo "Done. stripped -> boards_unrouted_{s}/ ; routed reference -> boards_{s}/"
"""
    (STRESS_TESTS / f"prep_{s}.sh").write_text(prep)
    os.chmod(STRESS_TESTS / f"prep_{s}.sh", 0o755)

    # regenerate fetch_setN.py -- pure boilerplate over manifest_setN.json, but
    # without it the set cannot be re-downloaded from a clean checkout.
    blurb = SET_BLURB.get(s, "")
    fetch = f'''#!/usr/bin/env python3
"""Fetch {s} .kicad_pcb sources listed in manifest_{s}.json (raw download).
{(chr(10) + blurb + chr(10)) if blurb else ""}
Downloads each board and its sibling project files -- the .kicad_pro (DRC floor,
#441) and the .kicad_dru (per-layer clearance rules, #498) --
into $STRESS_DIR/sources/github_{s}/. After fetching, run `bash prep_{s}.sh`
(needs KiCad's bundled python / pcbnew) to produce boards_{s}/ (routed
reference) + boards_unrouted_{s}/ (stripped).

  python3 fetch_{s}.py
  bash prep_{s}.sh

Auto-generated by assemble_corpus.py.
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
STRESS = Path(os.environ.get("STRESS_DIR", str(Path.home() / "Documents/kicad_stress_test")))
MANIFEST = HERE / "manifest_{s}.json"


def fetch_archive(b, dest):
    """Board shipped as a .zip (e.g. attached to a GitHub issue) rather than a
    raw .kicad_pcb URL. Download the archive, extract `archive_member` as the
    board, and take its siblings from the SAME directory inside the archive --
    the .kicad_pro (DRC floor, #441) and .kicad_dru (per-layer clearance, #498)
    travel with it. Returns True on success.
    """
    with tempfile.TemporaryDirectory() as td:
        zp = Path(td) / "src.zip"
        r = subprocess.run(["curl", "-sL", "--fail", b["archive_url"], "-o", str(zp)],
                           capture_output=True)
        if r.returncode != 0 or not zp.exists() or zp.stat().st_size == 0:
            return False
        try:
            with zipfile.ZipFile(zp) as z:
                z.extractall(Path(td) / "x")
        except zipfile.BadZipFile:
            return False
        member = Path(td) / "x" / b["archive_member"]
        if not member.exists():
            return False
        shutil.copy(member, dest)
        for ext in (".kicad_pro", ".kicad_dru"):
            sib = member.with_suffix(ext)
            if sib.exists():
                shutil.copy(sib, dest.with_suffix(ext))
        return True


def main():
    boards = json.loads(MANIFEST.read_text())
    out_dir = STRESS / "sources/github_{s}"
    out_dir.mkdir(parents=True, exist_ok=True)
    ok = 0
    for b in boards:
        dest = out_dir / Path(b["file"]).name
        if b.get("archive_url"):
            if fetch_archive(b, dest):
                ok += 1
                print(f"  OK  {{b['repo']:42}} {{dest.stat().st_size // 1024}}KB  "
                      f"[{{b.get('tier','?')}}] (archive)")
            else:
                print(f"  FAIL {{b['repo']}}  <- {{b['archive_url']}}")
            continue
        r = subprocess.run(["curl", "-sL", "--fail", b["raw_url"], "-o", str(dest)],
                           capture_output=True)
        if r.returncode != 0 or not dest.exists() or dest.stat().st_size == 0:
            print(f"  FAIL {{b['repo']}}  <- {{b['raw_url']}}")
            continue
        # siblings: never drop them. Without the .kicad_pro a board resolves its
        # DRC floor from the STOCK netclass (#441); without the .kicad_dru every
        # routing step and check_drc lose the per-layer/conditioned clearance
        # rules that OUTRANK --clearance (#498). A 404 under --fail can still
        # leave a zero-byte file, which reads as "rules present, none" -- drop it.
        for ext in (".kicad_pro", ".kicad_dru"):
            sib = dest.with_suffix(ext)
            subprocess.run(["curl", "-sL", "--fail",
                            b["raw_url"][: -len(".kicad_pcb")] + ext,
                            "-o", str(sib)], capture_output=True)
            if sib.exists() and sib.stat().st_size == 0:
                sib.unlink()
        ok += 1
        print(f"  OK  {{b['repo']:42}} {{dest.stat().st_size // 1024}}KB  [{{b.get('tier','?')}}]")
    print(f"\\n{{ok}}/{{len(boards)}} {s} sources -> {{out_dir}}")
    return 0 if ok == len(boards) else 1


if __name__ == "__main__":
    sys.exit(main())
'''
    (STRESS_TESTS / f"fetch_{s}.py").write_text(fetch)
    os.chmod(STRESS_TESTS / f"fetch_{s}.py", 0o755)
    n_new = len(by_set[s])
    print(f"{s}: {n_new} new boards -> github_{s}/ ; sibling .kicad_pro fetched: "
          f"{pros}/{n_new} ; manifest={len(manifest)} entries ; MAP={len(mapping)} ; "
          f"prep_{s}.sh + fetch_{s}.py regenerated")
print("done")
