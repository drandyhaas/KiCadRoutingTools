"""Read-once cache of the KICAD_* environment knobs.

The engine's experimental/diagnostic knobs were read with ``os.environ.get``
at their point of use -- some per net, per leg, or per congestion sample --
which both hammers the environ dict from hot paths and scatters the knob
inventory across a dozen modules. Every knob is read ONCE here, at import,
and stored as a plain module attribute; call sites read the attribute.

Semantics: a knob is its value at process start (first import). Harnesses that
pass knobs to CHILD processes via the environment are unaffected -- the child
re-reads at its own import (see memory: env vars must be EXPORTED for
subprocesses, an inline prefix misses children). Code that mutates
``os.environ`` mid-process and needs THIS process to see it calls
``refresh()`` afterwards.

Each attribute preserves the exact parse semantics its call site had (truthy
vs '1' vs default-on off-switch vs opt-in set) -- flipping one to a stricter
parse silently disables someone's recorded workflow. Argparse ``default=os.
environ.get(...)`` sites (route.py --ripup-* ) deliberately stay in place:
they are startup-once and self-document the override in --help.
"""
from __future__ import annotations

import os

# BLAS thread pools: default to 1 thread when the user has not chosen. The
# routers' numpy work is small-array elementwise/reduction ops, for which
# OpenBLAS/MKL worker threads only spin-wait (measured: route.py --help burned
# 2.25s user CPU in 0.68s wall, a full esp_prog route 10.0s vs 6.1s CPU at
# equal wall time). Must be set before numpy loads; this module is the first
# import of the router CLIs. A pre-set value (any) is respected.
for _blas_threads_var in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS",
                          "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS",
                          "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(_blas_threads_var, "1")
del _blas_threads_var

_OFF = ('0', 'off', 'false')
_ON = ('1', 'true', 'on')


def _truthy(name: str) -> bool:
    return bool(os.environ.get(name))


def _on_default(name: str, default: str = '1') -> bool:
    return os.environ.get(name, default) not in _OFF


def _opt_in(name: str) -> bool:
    return os.environ.get(name, '') in _ON


def _f(name: str, dflt: float) -> float:
    try:
        return float(os.environ.get(name, str(dflt)) or dflt)
    except ValueError:
        return dflt


def _i(name: str, dflt: int) -> int:
    try:
        return int(os.environ.get(name, str(dflt)) or dflt)
    except ValueError:
        return dflt


def _s(name: str, dflt: str = '') -> str:
    return os.environ.get(name, dflt)


#: KICAD_PROXIMITY_SUM values already warned about (refresh() re-reads).
_WARNED_PROXIMITY_SUM: set = set()


def refresh() -> None:
    """(Re)read every knob from os.environ (tests / in-process mutation)."""
    g = globals()

    # --- routing behavior switches (default ON, env turns OFF) -------------
    g['HYBRID_COUPLE'] = _on_default('KICAD_HYBRID_COUPLE', '')
    g['BUS_MULTIPOINT_SPAN'] = _on_default('KICAD_BUS_MULTIPOINT_SPAN')
    g['DIRECT_FIRST'] = _on_default('KICAD_DIRECT_FIRST')
    # In-loop stub-debris trim (default ON, KICAD_STUB_DEBRIS_TRIM=0
    # reverts): when a route commits, immediately prune the unused
    # branches of its own pre-existing stub tree AND any via they leave
    # dangling, so the freed cells are routable by the very next net --
    # sweep_dead_ends does the same board-wide but only at cleanup,
    # after every net has already routed around the debris (and it never
    # touches input vias at all).
    g['STUB_DEBRIS_TRIM'] = _on_default('KICAD_STUB_DEBRIS_TRIM')
    g['IMPEDANCE_NECKDOWN'] = (_s('KICAD_IMPEDANCE_NECKDOWN', '1').strip().lower()
                               not in ('0', 'false', 'no', 'off'))
    # #648 oracle source union: kicad-cli DRC gates the demand set, the
    # exact-fill source carries the geometry. =0 restores the pure exact
    # source for A/B.
    g['ORACLE_UNION'] = _s('KICAD_ORACLE_UNION', '1') != '0'
    # oracle_reconnect's base obstacle map is EXTENDED with the copper each
    # landed link adds instead of rebuilt (IncrementalBaseMap); =0 rebuilds
    # it on every board change, the old behaviour, for A/B.
    g['ORACLE_BASE_INCREMENTAL'] = _s('KICAD_ORACLE_BASE_INCREMENTAL', '1') != '0'
    # #650 in-run DRC floor sync: before anything grades the board mid-run,
    # lower the output's sibling .kicad_pro to the COPPER floors this run
    # routed to, so the in-run audit fills the pours the way the SHIPPED
    # board will. Until this, that sibling was the input's (seeded by
    # seed_project_for_output) and its looser declared floors pulled the
    # pours back further than the shipped board's -- measured on orangecrab:
    # 57 reported opens vs the 46 that ship (GND 19 vs 11), all of it
    # rules.min_hole_clearance 0.25 -> 0.0889. =0 restores the old staleness
    # for A/B.
    g['INRUN_FLOOR_SYNC'] = _s('KICAD_INRUN_FLOOR_SYNC', '1') != '0'
    g['NET_RESCUE'] = _s('KICAD_NET_RESCUE', '1') != '0'
    # KICAD_RESCUE_TRIES_BY_PARTS=1: the net rescue and the whole-net retries give a net in k parts 2(k-1) gap tries
    # (net_rescue._gap_tries) -- each part but the main one joined once and asked once in vain -- in place of
    # routing_defaults.RESCUE_MAX_EDGES_PER_NET, which stops a net in more than 9 parts short even when every try
    # joins one. Opt-in.
    g['RESCUE_TRIES_BY_PARTS'] = _opt_in('KICAD_RESCUE_TRIES_BY_PARTS')
    # KICAD_FINGER_EXITS: each finger of a mating edge connector keeps its EXIT -- its column, a millimetre
    # inward from its inner end -- free of other nets' vias (net_keepouts.derive_finger_bands 'exit'): a via at one
    # face's finger tip walls the facing finger on the other face, whose only way off is straight in. With it its
    # via place and its way in (docs/configuration.md). On by default; KICAD_FINGER_EXITS=0 turns it off.
    g['FINGER_EXITS'] = _on_default('KICAD_FINGER_EXITS')
    # #658 in-run river packing: pack each routed bus member's runs against
    # already-committed sibling runs at the copper choke point, BEFORE the
    # route becomes an obstacle -- the vacated lane is then free for every
    # later net in the SAME pass. Experimental; default off pending the
    # multi-board screen.
    g['PACK_INLINE'] = _s('KICAD_PACK_INLINE', '0') != '0'
    # #666 bare-ball escape rung inside the net rescue: a stripped or
    # never-fanned SMD ball (zero own copper, 'no rippable blockers found')
    # gets a dogbone escape (offset via + pad->via trace, via-in-pad clamp)
    # before gap routing / terminal escalation. =0 disables for A/B.
    g['BARE_PAD_ESCAPE'] = _s('KICAD_BARE_PAD_ESCAPE', '1') != '0'
    # #666/IO_9: when the strict bare-ball escape fails, allow a MOVABLE-cap
    # conflict IF the cap has a verified relocation -- the scoped post-write
    # cap move + oracle re-weld then clears the conflict. =0 disables.
    g['RESCUE_CAP_MOVE'] = _s('KICAD_RESCUE_CAP_MOVE', '1') != '0'
    # Terminal geometry escalation ("better than shipping opens", 2026-08-05):
    # post-rescue whole-net retry with track width + via size marching down
    # together toward the fab floor. =0 disables for A/B debugging.
    g['TERMINAL_ESCALATION'] = _s('KICAD_TERMINAL_ESCALATION', '1') != '0'
    # PR #535's idea as a #189 escalation rung: when the in-pad unblock via
    # fails (or #581 forbids via-in-pad), search this radius (mm) around the
    # boxed pad for the first spot where a through-via is legal on every
    # layer and inject a pad->via escape stub (the plane-tap machinery does
    # the search + trace). =0 disables the off-pad rung.
    g['ESCAPE_STUB_RADIUS'] = _f('KICAD_ESCAPE_STUB_RADIUS', 1.0)
    # #529 dynamic iterations, DEFAULT ON (=0 reverts to static caps): full
    # searches run at min(base, CLAMP) and earn +1x base tranches while the
    # heuristic keeps approaching, up to a flat 1e7 ceiling. CLAMP defaults
    # to 1e7 = no clamping (corpus: -29 incomplete nets over 150 boards);
    # set CLAMP=200000 as the deliberate speed-over-completion dial.
    g['DYNAMIC_ITERATIONS'] = _s('KICAD_DYNAMIC_ITERATIONS', '1') != '0'
    g['DYNAMIC_ITERATIONS_CLAMP'] = _i('KICAD_DYNAMIC_ITERATIONS_CLAMP', 10_000_000)

    # --- opt-in experiments (env turns ON) ----------------------------------
    g['COLLINEAR_VIAS'] = _opt_in('KICAD_COLLINEAR_VIAS')  # #487: on-axis vias
    # Proximity composition: SUM across sources (per-net / per-category,
    # deduped max WITHIN each source) instead of a flat per-cell max. Adds a
    # density gradient (10 stubs price higher than 1) at the cost of steeper
    # fields in dense escape regions. Values: '1'/'sum' = sum everywhere;
    # 'zoned' = sum in open field, MAX inside BGA escape fields (zone +
    # bga_proximity_radius) -- the sum win comes from open-field density,
    # while inside the escape collar the stacked foreign-stub fields price a
    # net's MANDATORY approach (lpddr4 A/B: deficit 1->2, 6x search).
    # 'softcap' (#584) = the global blend max + ALPHA*(sum - max) per cell,
    # everywhere: keeps the max-mode floor plus a fraction of the crowd
    # pressure, so density still repels but stacked fields near mandatory
    # approaches can't explode. ALPHA=0 reproduces max, ALPHA=1 reproduces
    # sum (both exactly, up to integer-cost rounding).
    # Off = historical max semantics everywhere.
    # Default = historical MAX. Briefly 'zoned' (s2 rescan -30 on the curated
    # set) -- REVERTED with MAX_RIPUP=5: the sets-11-15 holdout showed the two
    # together erasing the other flips' gains on ordinary boards (v4 -2% vs
    # lean -45% vs old defaults) at +37% CPU. zoned/sum/softcap remain opt-in
    # (retry-tier on knob-sensitive boards).
    _ps = _s('KICAD_PROXIMITY_SUM', '').strip().lower()
    if _ps in ('sum', 'zoned', 'softcap'):
        g['PROXIMITY_SUM_MODE'] = _ps
    elif _ps in _ON:
        g['PROXIMITY_SUM_MODE'] = 'sum'
    else:
        # A value no mode reads (a typo, an undocumented spelling) used to
        # fall through to MAX in silence, so a run "with" a composition
        # mode measured the default.
        if _ps and _ps not in _OFF and _ps not in _WARNED_PROXIMITY_SUM:
            _WARNED_PROXIMITY_SUM.add(_ps)
            import sys
            print(f"WARNING: KICAD_PROXIMITY_SUM={_ps!r} is not a composition "
                  f"mode (1/true/on/sum, zoned, softcap; 0/off/false = max): "
                  f"proximity costs compose by MAX", file=sys.stderr)
        g['PROXIMITY_SUM_MODE'] = ''
    g['PROXIMITY_SUM'] = bool(g['PROXIMITY_SUM_MODE'])
    g['PROXIMITY_SOFTCAP_ALPHA'] = _f('KICAD_PROXIMITY_SOFTCAP_ALPHA', 0.3)
    # #585 item 1: layer-aware stub proximity. The stub's OWN layer keeps the
    # full cost; other layers pay cost/M (M = n_layers/2 by default, so a
    # 2-layer board is unchanged and a 6-layer board discounts 3x) -- a via
    # escape near the stub still needs track room on other layers, just less
    # of it. KICAD_STUB_LAYER_M overrides M (>= 1).
    # #585 item 8's two pseudo-stub gates, split so each can be A/B'd alone.
    # Both ON = f785a7e's shipped behaviour, restored. They were briefly
    # defaulted OFF on a two-board 2x2 whose spread turned out comparable to its
    # own noise; two corpus A/Bs then measured ON BETTER (by 3 on 148 boards, by
    # 2 on 129 with smoothing restored -- 7 boards better vs 4 worse). Setting
    # =0 gives the pre-f785a7e behaviour: any footprint with >= min_pads pads
    # emits, and the proxy never retires. Kept as separate knobs because the two
    # gates are wildly asymmetric -- on spartan6's final board the retire gate
    # removes 95%% of emitters (667 -> 33 pads), the package gate 33%%.
    g['FINE_PITCH_PSEUDO_STUBS'] = _on_default('KICAD_FINE_PITCH_PSEUDO_STUBS')
    g['PSEUDO_STUB_RETIRE'] = _on_default('KICAD_PSEUDO_STUB_RETIRE')
    g['STUB_LAYER_AWARE'] = _opt_in('KICAD_STUB_LAYER_AWARE')
    g['STUB_LAYER_M'] = _f('KICAD_STUB_LAYER_M', 0.0)  # 0 = auto n_layers/2
    # (#585 item 2 -- excluding plane-destined nets' stubs -- was DECIDED
    # AS-IS, no knob: a pour needs reserved access space exactly like tracks.)
    # #585 item 4: per-package proximity fields (BGA/QFN/QFP, radius scaled
    # sqrt(n_pads/1000) x bga_proximity_radius clamped [2, cap]). Screened
    # NEGATIVE as a default (glasgow 7->10, oc midchain 23->26 -- the sqrt
    # scaling SHRINKS large-BGA rings, and tiny DFN/SOT packages classified
    # QFN add clutter); opt-in pending a scale-up-only / pad-floor variant.
    g['PACKAGE_PROXIMITY'] = _opt_in('KICAD_PACKAGE_PROXIMITY')
    # #585 item 3a: pre-existing (input-board) copper of rippable registered
    # nets emits track-proximity ghosts like copper routed this run (only
    # matters when track_proximity_cost > 0).
    g['TRACK_PROX_PREEXISTING'] = _opt_in('KICAD_TRACK_PROX_PREEXISTING')
    # per-tranche quantum = max(CELLS grid cells, PCT% of tranche-start best_h)
    g['DYNAMIC_ITERATIONS_QUANTUM_CELLS'] = _f('KICAD_DYNAMIC_ITERATIONS_QUANTUM_CELLS', 2.0)
    g['DYNAMIC_ITERATIONS_QUANTUM_PCT'] = _f('KICAD_DYNAMIC_ITERATIONS_QUANTUM_PCT', 2.0)
    # plateau grace: consecutive quantum-failing tranches tolerated before
    # denial (progress judged cumulatively over the plateau; emulates a wider
    # window without a bigger base)
    g['DYNAMIC_ITERATIONS_GRACE'] = _i('KICAD_DYNAMIC_ITERATIONS_GRACE', 0)
    g['MULTIPOINT_DENSE_FIRST'] = _opt_in('KICAD_MULTIPOINT_DENSE_FIRST')
    g['FANOUT_DIRECT'] = _opt_in('KICAD_FANOUT_DIRECT')
    # served-under-the-part deferral (2026-09-19): a ball whose net's every
    # off-footprint pad lies inside the ball field gets no escape stub
    g['FANOUT_SKIP_UNDER'] = _opt_in('KICAD_FANOUT_SKIP_UNDER')
    g['FANOUT_TOWARD_TARGETS'] = _opt_in('KICAD_FANOUT_TOWARD_TARGETS')
    # '' = follow the --plane-drop param (default auto); '0'/'off' forces the
    # plane-ball drop pass OFF, '1'/'auto' forces it ON -- the manifest-replay
    # A/B switch for #424 D2 (recorded chains carry no flag either way).
    g['FANOUT_PLANE_DROP'] = _s('KICAD_FANOUT_PLANE_DROP', '')
    # '0' reverts the surface-pour direct connect (plane-drop balls whose own-
    # layer same-net pour provably fills to the pad get NO via). Default ON.
    g['FANOUT_POUR_DIRECT'] = _s('KICAD_FANOUT_POUR_DIRECT', '1') != '0'
    # Near-miss companion to pour-direct (#652): a plane-drop ball whose own-
    # layer pour's MAIN component stops just short of the pad (within
    # KICAD_FANOUT_POUR_TRACK_R mm, default 2.0) gets a short surface track
    # into the fill instead of a via -- the other half of the human dog-bone
    # economy. '0' reverts. Default ON.
    g['FANOUT_POUR_TRACK'] = _s('KICAD_FANOUT_POUR_TRACK', '1') != '0'
    g['FANOUT_POUR_TRACK_R'] = float(_s('KICAD_FANOUT_POUR_TRACK_R', '2.0') or 2.0)
    # #652 directive 2: rip-swap rescue for terminally dropped fanout balls
    # (evict the nearest committed neighbour escape, re-escape both as a pair
    # at the fab floor; strict-win only). '0' reverts. Default ON.
    g['FANOUT_RIP_RESCUE'] = _s('KICAD_FANOUT_RIP_RESCUE', '1') != '0'
    # #652 directive 1: surface (channel-engine) rescue for balls the via
    # floor cannot serve at the array pitch. '0' reverts. Default ON.
    g['FANOUT_SURFACE_RESCUE'] = _s('KICAD_FANOUT_SURFACE_RESCUE', '1') != '0'
    # #652 human-survey escapes: lane-walked dog-bones (gap sites are a POOL
    # reached by riding the inter-row lane; k = max gaps walked) and pair
    # dive-first (diff pairs drop coupled vias at the first gap row instead
    # of running surface legs that wall the single-ended corridors). '0'
    # reverts each. Defaults ON.
    g['FANOUT_LANE_WALK'] = _s('KICAD_FANOUT_LANE_WALK', '1') != '0'
    g['FANOUT_LANE_WALK_MAX'] = _i('KICAD_FANOUT_LANE_WALK_MAX', 3)
    g['FANOUT_PAIR_DIVE'] = _s('KICAD_FANOUT_PAIR_DIVE', '1') != '0'
    g['STOP_CLEANUP'] = _opt_in('KICAD_STOP_CLEANUP')
    g['TAP_RELOCATION'] = _opt_in('KICAD_TAP_RELOCATION')  # phase-3 tap pocket moves
    # #536 octolinear route smoothing (cleanup_pipeline pass 9b): collapse
    # staircase micro-jogs into diagonal+axis shortcuts, DRC-checked, output
    # strictly octolinear. Tri-state like KICAD_FANOUT_PLANE_DROP: '' (unset,
    # default) = follow the FRONT's default -- ON for the single-ended route
    # step, OFF for diff pairs and the plane file-round-trip; '1' forces on,
    # '0' forces off. Protected copper (diff pairs, length/time-matched,
    # impedance-declared, locked) is never touched regardless. Pour cuts the
    # shortcut may inflict are the plane finalize / kicad-oracle recheck's
    # job, which runs after cleanup on both fronts.
    g['SMOOTH_ROUTE'] = _s('KICAD_SMOOTH_ROUTE', '')
    # #600 improvement gate: refuse to ship a board this run made WORSE (more
    # previously-connected nets broken than newly connected). '0' disables --
    # for A/B, and for the rare case where an operator genuinely wants the
    # regressed board on disk to inspect it.
    g['IMPROVEMENT_GATE'] = _s('KICAD_IMPROVEMENT_GATE', '1') != '0'
    # #1260 foreign-pour guard: a pour island of a zone net outside the run
    # that no routed net has a terminal inside is a hard obstacle, since a
    # track can only cut it. '0' turns it off, for A/B.
    g['POUR_GUARD'] = _s('KICAD_POUR_GUARD', '1') != '0'
    g['PLANE_PARTIAL_RESTORE'] = _s('KICAD_PLANE_PARTIAL_RESTORE') == '1'
    g['DUMP_BATCH_KWARGS_CONTINUE'] = _s('KICAD_DUMP_BATCH_KWARGS_CONTINUE') == '1'
    # #530 replay compatibility: read --clearance the pre-#530 way (#439), as a
    # CEILING that caps EVERY net class -- Default included -- at min(class,
    # value). Since decision 2 an explicit --clearance IS the Default class
    # for the run, so a late chain step saying 0.2 after an earlier step
    # lowered the project's class to 0.1 now routes at 0.2 where 0.21.4
    # routed at 0.1 (rp2040_dev: 3 nets that fit at 0.1 do not at 0.2). A
    # corpus manifest recorded under the old reading therefore measures the
    # semantics change, not the engine; this knob rides `cloud_replay_sets
    # --env` so an A/B arm can replay those manifests like-for-like. Never
    # set it for a real run -- pass --clearance-ceiling instead.
    g['CLEARANCE_LEGACY_CEILING'] = _s('KICAD_CLEARANCE_LEGACY_CEILING') == '1'

    # #946/#1012: the render theme. 'light' (default since #1081) for EVERY
    # render; 'dark' -- KiCad's own canvas -- is one flag or variable away.
    # The knob is for a PRODUCER making a figure for a light-background
    # document, not for a viewer -- a rendered file's ground cannot be changed
    # afterwards.
    g['RENDER_THEME'] = _s('KICAD_RENDER_THEME', 'light')

    # --- truthy diagnostics / overrides -------------------------------------
    g['UNBLOCK_DEBUG'] = _truthy('KICAD_UNBLOCK_DEBUG')
    g['TAP_CROSS_SCAN'] = _truthy('KICAD_TAP_CROSS_SCAN')
    g['OBSTACLE_AUDIT'] = _truthy('KICAD_OBSTACLE_AUDIT')
    # Check every single-net map derived incrementally from a shared no-net
    # base (obstacle_map.incremental_net_map) against a fresh build, by
    # content digest; a mismatch raises. Debug only: it pays the full build.
    g['NET_MAP_VERIFY'] = _truthy('KICAD_NET_MAP_VERIFY')
    g['PLANE_MAP_PARITY'] = _truthy('KICAD_PLANE_MAP_PARITY')
    # #678 pour-promise DEFENCE (the copper-changing half: the
    # pad-anchored custody weld links and the ship-time promise-scoped
    # oracle weld). OPT-IN, for the reason KICAD_ORACLE_SUMMARY below
    # records: the AUDIT is disclosure and is always on, but welding a
    # carved-off ball back CHANGES COPPER, and no A/B has established that
    # it pays. It is not for want of trying, and the reason is worth
    # keeping: the orangecrab chain this was tried on CANNOT decide it.
    # Two replays of IDENTICAL code (commit 2e15780d) over that recorded
    # 15-command chain graded 1 vs 3 DRC and 8 vs 14 connectivity issues --
    # that is the chain's own run-to-run spread, from the oracle/kicad-cli
    # stage (see the repair-wobble finding: kicad-cli jitters reported
    # anchor coordinates between identical invocations). A single-board,
    # single-run comparison on it measures that spread, not the change. So
    # the standing rule applies -- a default change needs a corpus A/B.
    # THAT A/B HAS NOW RUN (2026-09-04, sets 1-5 on Modal, 72 boards
    # complete in both arms, same commit d0278273): real DRC 21 vs 21 --
    # unchanged -- and unconnected nets 86 -> 85, from ONE board improving
    # (orangecrab 6 -> 5) with NO board regressing anywhere. The eligible
    # denominator is 16 boards (a BGA fanout step AND a plane step, i.e.
    # able to promise a ball and then carve it), so that is 1 of 16, and
    # the one that moved is the board carrying 180 recorded promises.
    # First real evidence the weld does what it claims, and no measured
    # cost -- but one board is under the repo's own two-board bar for a
    # default change, so it stays opt-in pending a wider corpus.
    # Disclosure is fine to make environment-dependent; copper is not.
    g['POUR_PROMISE_WELD'] = _opt_in('KICAD_POUR_PROMISE_WELD')
    g['SETTLE_DEBUG'] = _truthy('KICAD_SETTLE_DEBUG')
    # route.py's end-of-run oracle summary check (one staged
    # kicad-cli DRC per run). Now OPT-IN (KICAD_ORACLE_SUMMARY=1), reverted
    # from default-on: it was billed as "strictly additive -- only ADDS
    # failure disclosure", but it also APPENDS to failed_multipoint, which
    # the reconcile gate reads, so oracle-open nets were retried and the
    # board's copper changed. That made routing depend on whether kicad-cli
    # is INSTALLED: the cloud image of the day shipped no KiCad, so the retry
    # never fired there and the same commit produced different copper locally
    # vs in the container -- the lora_v3 failure mode (7 DRC without KiCad,
    # 0 with), and it silently breaks A/B comparability. Disclosure is fine to
    # make environment-dependent; copper is not. See issue #675.
    #
    # (The stress image HAS carried KiCad since 2026-08-23 -- `--with-kicad` is
    # cloud_replay_sets' default. That does not retire the argument, it sharpens
    # it: the image is now a per-wave CHOICE, so a `--no-kicad` arm and a default
    # one at the same commit would differ in copper, not just in disclosure.)
    g['ORACLE_SUMMARY'] = _opt_in('KICAD_ORACLE_SUMMARY')
    # #648's third link-source branch (exact-fill -> kicad-cli -> raster).
    # OPT-IN on purpose: a silent fallback would make the oracle run off a
    # different source depending on whether KiCad is installed, i.e. make
    # COPPER environment-dependent -- the exact failure #675 reverted the B-1
    # check for. Opt in and you accept a weaker source knowingly.
    g['RASTER_ORACLE'] = _opt_in('KICAD_RASTER_ORACLE')
    # HOT knobs (measured, not guessed): on splitflap_driver one route reads
    # KICAD_VIA_RUNG 902 times -- these sit inside per-net / per-endpoint
    # loops, which is exactly the "hammers the environ dict from hot paths"
    # this module exists for. Every other bare-read knob in the tree
    # measured 1-2 reads per run and is left at its call site.
    # Parse semantics preserved: VIA_RUNG is a =='2' string test with default
    # '2' (so '1' or anything else disarms), and POUR_LAUNCH_FRAG keeps its
    # `or 0` empty-value rule -- see below for the one deliberate deviation.
    g['VIA_RUNG_2'] = os.environ.get('KICAD_VIA_RUNG', '2') == '2'
    # NOT _f(): the call site was `float(get(name, '1.0') or 0)`, so an
    # EMPTY value means 0.0 (threshold disabled) where _f would hand back the
    # 1.0 default -- silently re-enabling a threshold someone turned off,
    # which is precisely the "stricter parse disables a recorded workflow"
    # this module's docstring warns about. Preserved exactly. The one
    # deliberate difference: garbage used to raise ValueError mid-route, and
    # now falls back to the default; a crash is nobody's workflow.
    _plf = os.environ.get('KICAD_POUR_LAUNCH_FRAG', '1.0')
    try:
        g['POUR_LAUNCH_FRAG'] = float(_plf or 0)
    except ValueError:
        g['POUR_LAUNCH_FRAG'] = 1.0
    g['GATE_DEBUG'] = _truthy('KICAD_GATE_DEBUG')
    g['NO_SWEEP_PLATED'] = _truthy('KICAD_NO_SWEEP_PLATED')
    g['NO_SOFT_JOINT_BRIDGE'] = _truthy('KICAD_NO_SOFT_JOINT_BRIDGE')
    # #811 collinear merge (default ON, KICAD_MERGE_COLLINEAR=0 ablates).
    # The pass moves no copper, so this is an A/B isolation knob like
    # KICAD_NO_SOFT_JOINT_BRIDGE, not a behaviour choice.
    g['MERGE_COLLINEAR'] = _on_default('KICAD_MERGE_COLLINEAR')
    g['BOARD_LEDGER'] = _truthy('KICAD_BOARD_LEDGER')
    # "x,y" via position string ('' = off; consumers test truthiness + parse)
    g['RESCUE_DEBUG_VIA'] = _s('KICAD_RESCUE_DEBUG_VIA')
    g['MEM_PROBE'] = _truthy('KICAD_MEM_PROBE')
    g['ALLOW_STAGGERED_BGA'] = _truthy('KICAD_ALLOW_STAGGERED_BGA')
    g['QFN_UNDERPAD_NO_ALT_STAGGER'] = _truthy('QFN_UNDERPAD_NO_ALT_STAGGER')
    # #846 how far --allow-via-in-pad's escape-axis ladder may reach:
    # 'full' (default) | 'pad' | 'barrel'. An A/B isolation knob like
    # KICAD_QFN_UNDERPAD_ERASED_GATE, not a behaviour choice -- the ladder was
    # named `_onpad` and documented as on-pad offsets, but its increment is the
    # INTER-NET stagger, which on a fine-pitch part exceeds the pad, so only
    # k = 0 is guaranteed on it. The three arms answer "what if it meant what
    # it said": 'pad' keeps offsets whose via CENTRE stays on the pad
    # (|k*step| <= pad_width/2), 'barrel' keeps only those whose whole BARREL
    # does (|k*step| <= pad_width/2 - via_size/2), which on every board
    # measured collapses the ladder to [0.0]. The two are very different
    # restrictions and are named separately for that reason. An unrecognised
    # value is 'full', so a typo cannot silently shorten the ladder.
    g['QFN_ONPAD_REACH'] = _s('KICAD_QFN_ONPAD_REACH', 'full').strip().lower()
    # qfn_fanout's METHOD when the step names none (--method): 'auto' (the
    # lattice on a board with inner copper layers, stubs on one without),
    # 'stubs' (the stub fanout) or 'lattice' (the part's lattice, the stub
    # fanout its backup part by part -- qfn_fanout.lattice_method). Unset
    # (''), the engine takes lattice_method.DEFAULT_METHOD ('auto'). Read by
    # the engine, so a recorded chain, autoroute and the GUI all take it; a
    # corpus arm forces one with --env KICAD_QFN_METHOD=stubs.
    g['QFN_METHOD'] = _s('KICAD_QFN_METHOD', '').strip().lower()
    # PROGRESS LINES (progress_stages.line_callback): a CLI main prints its
    # engine's progress reports as KRT_PROGRESS lines, for a front-end that
    # runs it as a child and reads them (the Autorouter tab, the Fanout tab's
    # lattice child set it). Display only: no copper reads it, so a replay
    # does not carry it (_NOT_REPLAYED_NAMES).
    g['PROGRESS_LINES'] = _opt_in('KICAD_PROGRESS_LINES')
    # #619 which halves of the nets_to_route erasure the under-pad escape tests
    # its pad->via stub against: 'all' (default) | 'via' | 'seg' | 'off'.
    # An A/B isolation knob like KICAD_NO_SOFT_JOINT_BRIDGE, not a behaviour
    # choice -- the halves are NOT additive (the via half changes which offsets
    # are chosen, so it moves the SEGMENT residual too: on routed_output U2 it
    # takes seg 25 -> 12 without testing a single segment), so attributing a
    # half needs an arm that runs only that half. An unrecognised value is
    # 'all', so a typo cannot silently disable the gate.
    g['QFN_UNDERPAD_ERASED_GATE'] = _s('KICAD_QFN_UNDERPAD_ERASED_GATE',
                                       'all').strip().lower()

    # --- numeric knobs -------------------------------------------------------
    # Rasterization memo budget (MB, shared convention across the capsule/
    # polygon caches in routing_utils/obstacle_map). Profiling: 64MB cycled
    # ~40x on orangecrab (69% hit rate where ~99% is available). Parallel
    # stress workers multiply per-process caches -- export a smaller value
    # there.
    g['RASTER_CACHE_MB'] = _f('KICAD_RASTER_CACHE_MB', 256.0)
    # #622 victim-priority restore (ported from bus622-take2 a693919b): a rip
    # victim whose terminal reroute failed AND whose full restore is
    # short-refused gets its channel back -- the squatting nets (routed since
    # the rip, rippable this run) are ripped + requeued, the victim restored
    # whole and protected from re-ripping. Runs ONCE, at the reroute queue's
    # drain, and only inside a reconcile sub-run.
    #
    # DEFAULT ON since the sets 1-5 A/B (2026-08-30). Ported opt-in and armed
    # for measurement; the arm beat the stack on BOTH axes -- real DRC 23 -> 18
    # and incomplete nets 125 -> 120 over 74 boards, 4 boards improved and 1
    # regressed (keks +1). No broad harm, which is the result that would have
    # argued against it.
    #
    # The connectivity win is concentrated (zynq_ad9364 supplies all 5), so this
    # rests as much on PRINCIPLE as on the corpus: a rip is a trade, #85 already
    # refuses to commit one that is not a net improvement, but that check runs
    # at RIP time. When the victim's reroute later fails and its full restore is
    # refused because the ripper's copper now holds the channel, the trade has
    # silently failed -- ripper gained, victim ships broken, nothing re-checks.
    # This closes that gap at the last moment before shipping, and the squatters
    # are REQUEUED rather than dropped, so it is a re-run of the exchange rather
    # than a reversal of it. KICAD_VICTIM_RESTORE=0 reverts.
    g['VICTIM_RESTORE'] = _on_default('KICAD_VICTIM_RESTORE')
    # #622 pocket-stuck rip targeting (ported from bus622-take2 947698d6): when
    # one A* direction exhausts at <=20% of the other side's iterations, the rip
    # ladder re-analyzes THAT direction's blocked cells alone. The union let the
    # wide frontier's cell counts swamp the pocket's wall -- SDQ11 sat frozen at
    # 44 backward iterations across 6 rips with its two wallers named at attempt
    # 0 and never ripped.
    #
    # OPT-IN here, though the source shipped it default ON -- its own commit
    # message says "Corpus screen owed before any main merge (default-ON search
    # change)", and that screen has not run on main's corpus. KICAD_POCKET_RIP=1
    # arms it for the A/B.
    g['POCKET_RIP'] = _opt_in('KICAD_POCKET_RIP')
    g['BUS_CORRIDOR_PROBE_VIA_MULT'] = _f('KICAD_BUS_CORRIDOR_PROBE_VIA_MULT', 20.0)
    g['BUS_MAX_CORRIDOR_LAYER_CHANGES'] = _i('KICAD_BUS_MAX_CORRIDOR_LAYER_CHANGES', 1)
    g['TAP_RELOCATION_MAX'] = _i('KICAD_TAP_RELOCATION_MAX', 2)
    g['SEAM_SE_RATIO'] = _f('KICAD_SEAM_SE_RATIO', 1.3)
    g['SEAM_SE_MAX'] = _i('KICAD_SEAM_SE_MAX', 16)
    g['HYBRID_COUPLE_RADIUS'] = _f('KICAD_HYBRID_COUPLE_RADIUS', 1.0)
    g['CONGESTION_COST'] = _f('KICAD_CONGESTION_COST', 0.0)
    g['CONGESTION_BIN'] = _f('KICAD_CONGESTION_BIN', 1.0)
    g['CONGESTION_THRESHOLD'] = _f('KICAD_CONGESTION_THRESHOLD', 0.30)
    g['CONGESTION2'] = {
        'cost': _f('KICAD_CONGESTION2_COST', 0.0),
        'thresh': _f('KICAD_CONGESTION2_THRESHOLD', 0.5),
        'bin': _f('KICAD_CONGESTION2_BIN', 1.0),
        'exempt_r': _f('KICAD_CONGESTION2_EXEMPT_R', 1.0),
        'ramp_top': _f('KICAD_CONGESTION2_RAMP_TOP', 2.0),
    }
    # History-based negotiated congestion (#590, PathFinder): permanent
    # per-cell bump at each conflict event. See history_congestion.py.
    # v2 (contest-targeted): the primary event charges the frontier∩blocker
    # INTERSECTION (the cells one net holds and another stalled against) at
    # the full increment. v2 switched the v1 whole-footprint rip stamp and
    # raw-frontier charge off on a local diagnosis, not a measurement; the
    # corpus then put the rip stamp back (the contest alone, and contests plus
    # frontier without rip stamps, both measured worse), and the frontier
    # ships at 0.25 only as part of the winning arm -- no "rips + contests,
    # no frontier" arm was ever run.
    # #590 SHIPPED DEFAULT = the "v1flat_01" arm: the flat diffuse field at dose
    # 0.1 / cap 0.5, whole-footprint rip stamps at full weight, raw frontier at
    # 0.25, and NO escalation. Best of every arm on the two corpora that
    # compared arms (sets 1-10, 11-20; sets 21-27 ran it against off); see
    # the promotion note in history_congestion.py for the evidence AND for the
    # caveat (the win is concentrated on congested boards; a pre-registered
    # sets 21-27 test did not clear its own bar). KICAD_HISTORY_COST=0 restores
    # the pre-promotion OFF state for A/B.
    g['HISTORY'] = {
        'cost': _f('KICAD_HISTORY_COST', 0.1),            # 0 = disabled
        'cap': _f('KICAD_HISTORY_CAP', 0.5),              # 0 = uncapped
        'radius': _f('KICAD_HISTORY_RADIUS', 0.25),       # mm beyond half-width (rip stamp)
        'blocked_weight': _f('KICAD_HISTORY_BLOCKED_WEIGHT', 0.25),  # raw frontier residue
        'rip_weight': _f('KICAD_HISTORY_RIP_WEIGHT', 1.0),  # v1 whole-footprint rip stamp
        'escalate': _f('KICAD_HISTORY_ESCALATE', 0.0),   # repeat-contest multiplier (0 = flat)
        'max_cells': _i('KICAD_HISTORY_MAX_CELLS', 500_000),
    }
    # Global planning pass (#589): rough-route every net before detailed
    # routing; predicted paths become soft corridor reservations and inform
    # net ordering. See global_plan.py. Opt-in experiment; 'cost' and 'order'
    # are independent so the A/B arms (reservations-only / order-only / both)
    # are all expressible under the one master gate.
    # A RUN'S NETS PLANNED TOGETHER (plan_together): whole routes for the run's signal nets, found with one another
    # in view before any is routed, each then routed by its plan in place of a search. Opt-in.
    g['PLAN_TOGETHER'] = _opt_in('KICAD_PLAN_TOGETHER')
    # ...and its hooks for a step that runs it for its own ends (the bus step: its pass for the parts its lanes' nets
    # end on, and its check of the board it hands on): the most pads a planned net may have and the plan's rounds
    # (0: the module's own), and a file for the plan's verdict alone -- its report written there as JSON, the run
    # ended before it routes anything.
    g['PLAN_MAX_PADS'] = _i('KICAD_PLAN_MAX_PADS', 0)
    g['PLAN_ROUNDS'] = _i('KICAD_PLAN_ROUNDS', 0)
    g['PLAN_ONLY'] = _s('KICAD_PLAN_ONLY')
    # ...and, with it, THE NETS WITH NO WAY ALONE (plan_together.plan_routes' `verdict`): each net's first leg
    # searched once, no route priced against another and none kept -- a net has no way where that leg has none,
    # which no other net's route decides. The report's `boxed` is the whole plan's; its other keys are empty (no
    # supply pad's via is asked).
    g['PLAN_BOXED_ONLY'] = _opt_in('KICAD_PLAN_BOXED_ONLY')
    # ...and THE SUPPLY PADS' VIAS planned with them (plan_together.plan_run, `taps`): 1 the pads on no layer their
    # net pours on, 2 those of a net poured on an inner layer too whose own layer's pour is an outer one. Opt-in.
    g['PLAN_TAPS'] = _i('KICAD_PLAN_TAPS', 0)
    # ...and of the pads left to a pour of their own layer, THOSE THE PLAN'S ROUTES CUT OFF IT (plan_together.
    # cut_judge), where no way is left them to a via among the routes: each given a via by the same plan, the routes
    # found again round it. 1 the pads the pour joined before the plan, 2 those it did not join either, 3 as 2 on the
    # fill that is sure to be made (no marginal channel credited), and: a via of the plan the routes fenced off its
    # pour found again; a pad of a net with one pour given copper of its own layer to the pour beyond the cut; a via
    # may land on any piece of its net's pour that two or more of the net's pads stand over. Opt-in, with
    # KICAD_PLAN_TAPS.
    g['PLAN_TAPS_CUT'] = _i('KICAD_PLAN_TAPS_CUT', 0)
    # ...and THE PADS NAMED TO THE PLAN, as PART.PAD with commas or spaces between: those an earlier pass of the same
    # step found on an island of their layer's pour after all its routes -- each given a via by the plan from its
    # first round. With KICAD_PLAN_TAPS.
    g['PLAN_TAPS_PADS'] = _s('KICAD_PLAN_TAPS_PADS')
    # THE CHAIN'S OWN (autoroute.route_passes, _later_args), each off unless set:
    # - KICAD_AUTOROUTE_LATER_RIP=1: a route pass after a rung's first may rip any copper the passes before it laid
    #   (--rip-existing-nets '*': never a protected net nor locked copper);
    # - KICAD_AUTOROUTE_LATER_ITERATIONS=N: ...and searches from a budget of N iterations (--max-iterations N).
    g['AUTOROUTE_LATER_RIP'] = _opt_in('KICAD_AUTOROUTE_LATER_RIP')
    g['AUTOROUTE_LATER_ITERATIONS'] = _i('KICAD_AUTOROUTE_LATER_ITERATIONS', 0)
    g['GLOBAL_PLAN'] = {
        'enable': _opt_in('KICAD_GLOBAL_PLAN'),
        # a plan made OUTSIDE the router: JSON {net name: [[x mm, y mm, layer name], ...]}, read in place of the
        # probes (global_plan._plan_from_file); the plan's other knobs apply to it as to a probed one
        'file': _s('KICAD_GLOBAL_PLAN_FILE', ''),
        # THE NET'S OWN WAY IN THE PLAN AS ITS LANE (global_plan.plan_lane_path, lane_price): what a step off it costs
        # the net, in steps on the lane (0 = the plan's ways are no lanes). Free within lane_free mm of the way on the
        # way's layer there, the price rising over lane_ramp mm to the full one. A bus's corridor is priced the same
        # way, at routing_defaults.LANE_COST where this is 0.
        'lane_cost': _f('KICAD_GLOBAL_PLAN_LANE_COST', 0.0),
        'lane_free': _f('KICAD_GLOBAL_PLAN_LANE_FREE', 0.2),
        'lane_ramp': _f('KICAD_GLOBAL_PLAN_LANE_RAMP', 1.0),
        'cost': _f('KICAD_GLOBAL_PLAN_COST', 0.0),      # mm-equiv reservation cost; 0 = no reservations (glasgow: 0.15 HURT, 0.05 mildly helped)
        'radius': _f('KICAD_GLOBAL_PLAN_RADIUS', 1.0),  # falloff radius (mm) beyond half-width
        'hweight': _f('KICAD_GLOBAL_PLAN_HWEIGHT', 2.3),  # probe A* weight (glasgow: 2.3 == 4.0 verdict+cost; 1.0 worse AND 72x probes)
        'iters': _i('KICAD_GLOBAL_PLAN_ITERS', 5000),   # static probe cap; <=10k disarms #529 extension
        'order': _s('KICAD_GLOBAL_PLAN_ORDER', 'share'),  # ''=keep | planar (crossings) | share (share-peel, glasgow winner) | share_rev (reversed peel: cliques first) | contended
        'c2': _opt_in('KICAD_GLOBAL_PLAN_C2'),          # seed congestion-v2 demand with rough paths
        # Reservation cost multiplier INSIDE the BGA escape collars (zone +
        # bga_proximity_radius): corridors converge there by NECESSITY, so
        # stacked reservations price the mandatory approach (the #584 zoned
        # lesson, predicted by the issue). 1.0 = off, 0 = no reservations
        # inside collars.
        'zone_scale': _f('KICAD_GLOBAL_PLAN_ZONE_SCALE', 1.0),
        # Clique-aware layer levers (#589 options 1+2): 'layer'=pref arms the
        # SOFT per-net step-cost discount on the plan-assigned layer;
        # 'swaps'=1 MOVES stub copper onto the assigned layer up front via
        # the validated stub-switch path. Either arms the assignment itself
        # (share-graph cliques round-robined across their corridor's viable
        # layers).
        'layer': _s('KICAD_GLOBAL_PLAN_LAYER', ''),     # '' off | 'pref'
        'layer_discount': _f('KICAD_GLOBAL_PLAN_LAYER_DISCOUNT', 0.7),
        # #658: multiply NON-home cheap layers' step costs for assigned
        # nets (defection tax; 1.0 = off). The discount alone is proven
        # too weak to pack buses.
        'layer_tax': _f('KICAD_GLOBAL_PLAN_LAYER_TAX', 1.0),
        # #658 river mode: buses (endpoint-pair groups >= 4) route
        # consecutively in lateral order; each member's attraction lane is
        # its predecessor's REALIZED copper (follow-the-leader packing).
        'river': _opt_in('KICAD_GLOBAL_PLAN_RIVER'),
        'river_debug': _opt_in('KICAD_GLOBAL_PLAN_RIVER_DEBUG'),
        # #658 power discipline: per-layer cost MULTIPLIERS for power nets
        # (space list aligned with --layers; -1 forbids; '' = off).
        'power_layer_costs': _s('KICAD_POWER_LAYER_COSTS', ''),
        'swaps': _opt_in('KICAD_GLOBAL_PLAN_SWAPS'),
        # Layer-assignment source: 'clique' = round-robin across each
        # share-clique's viable layers (v1; built for BLIND probes that all
        # pile onto one layer); 'probe' = each net's OWN rough-path
        # majority layer -- only meaningful with SEQ probes, whose paths
        # already spread like the human board's. 'probe' + SWAPS pays the
        # net's first dive mechanically (stub moved before any map build),
        # bypassing the via-economics veto that made the soft discount and
        # attraction inert (adherence 37% attracted vs 38% not).
        'layer_mode': _s('KICAD_GLOBAL_PLAN_LAYER_MODE', 'clique'),
        'debug': _opt_in('KICAD_GLOBAL_PLAN_DEBUG'),    # ordering forensics dump
        # Sequential-aware probing (#589 v2-lite, negotiated-congestion in
        # ONE pass): each successful probe's corridor is stamped into the
        # shared probe map as a soft ghost (compute_ripped_route_costs rows
        # at _SEQ_COST/_SEQ_RADIUS), so later probes SEE earlier probes and
        # spread laterally/across layers instead of all piling onto the
        # cheapest layer (the human-anchor finding: probes 98.7% F.Cu vs
        # human 50% on glasgow -- mutually-blind probes fake the demand map
        # the ordering/layer levers consume).
        'seq': _opt_in('KICAD_GLOBAL_PLAN_SEQ'),
        'seq_cost': _f('KICAD_GLOBAL_PLAN_SEQ_COST', 0.15),
        'seq_radius': _f('KICAD_GLOBAL_PLAN_SEQ_RADIUS', 1.0),
        # Probe-only via cost override (grid steps; 0 = keep config's).
        # config.via_cost 75 =~ 3.75mm-equiv means a blind/soft-ghosted
        # probe will trade many mm of lateral squeeze before paying a via
        # pair -- the human solution pays ~1 via/net to spread layers.
        'probe_via_cost': _i('KICAD_GLOBAL_PLAN_VIA_COST', 0),
        # Front-load list (#589 escape-risk ordering experiment): a file of
        # net names (one per line); listed nets move to the FRONT of their
        # #472 partition block in file order, others keep relative order.
        # Solo forensics: walled nets route human-style (dive early) when
        # the board is open -- they fail only when routed late, after
        # in-run copper consumes their via sites. Oracle test: front-load
        # the known failure set and see if completion follows.
        'order_file': _s('KICAD_GLOBAL_PLAN_ORDER_FILE', ''),
        # #658: probe power/plane nets FIRST so (with SEQ ghosts) every
        # signal probe sees their approximate corridors -- the measured
        # origin of the first plan divergences is the unmodeled power
        # trees' early copper.
        'power_first': _opt_in('KICAD_GLOBAL_PLAN_POWER_FIRST'),
        # Plan-directed escape fanout (#589): for a plan-assigned end still
        # on a non-assigned layer with no swappable stub and no fitting
        # pad-center via, place a DOGBONE (offset via + pad->via trace,
        # tap_pad_with_escalation) BEFORE any obstacle map exists -- the
        # human's escape-first move (0.4-1.8mm surface stub + one via +
        # inner-layer run on exactly the nets our chains fail; wave26: 53
        # of 66 swap declines were 'no via fits at the pad CENTER').
        'escape': _opt_in('KICAD_GLOBAL_PLAN_ESCAPE'),
        'escape_radius': _f('KICAD_GLOBAL_PLAN_ESCAPE_RADIUS', 1.5),
        # Offline-analysis dump (#589 plan-quality scoring): write the full
        # plan state (rough paths, both conflict graphs, layer prefs, the
        # order actually used + the front partition) as JSON to this path
        # right after apply_plan_order; '_EXIT' stops the run there so a
        # dump costs seconds, not a route step.
        'dump': _s('KICAD_GLOBAL_PLAN_DUMP', ''),
        'dump_exit': _opt_in('KICAD_GLOBAL_PLAN_DUMP_EXIT'),
    }

    # --- strings -------------------------------------------------------------
    g['HYBRID_LEG_DEBUG'] = _s('KICAD_HYBRID_LEG_DEBUG')   # truthy; '2' = verbose
    g['LEDGER_TRACE'] = _s('KICAD_LEDGER_TRACE')
    g['STOP_AFTER'] = _s('KICAD_STOP_AFTER')
    g['STOP_FILE'] = _s('KICAD_STOP_FILE')
    g['DUMP_BATCH_KWARGS'] = _s('KICAD_DUMP_BATCH_KWARGS')  # dump file path
    # raw override for underpad outer-ring count ('' = keep the caller's
    # default, which differs by escape method; consumer parses float/inf)
    g['UNDERPAD_OUTER_RINGS'] = _s('KICAD_UNDERPAD_OUTER_RINGS')


refresh()


# --- #653: what was actually set, for the log and the JSON summary ----------
#
# Knobs are read once at import and never echoed, so a wave launched from a
# shell that exported KICAD_* inherited them SILENTLY and its logs were
# indistinguishable from a clean run. Measured cost: a whole A/B baseline
# (orangecrab, "33 issues") was env-contaminated -- same commit, flags, .so and
# python graded 37 clean -- and the cause could only be INFERRED, because
# nothing in the log recorded what was set. These two helpers make a dirty
# baseline detectable post-hoc instead of by re-running.
#
# Reported as the RAW environment, not the parsed attributes above: the point
# is to record what the operator's shell actually handed this process,
# including a knob this build does not know about (a knob from a branch, or
# one deleted since) -- exactly the case a parsed inventory would hide.

# KiCad's own installation variables are NOT knobs: the versioned dirs
# (KICAD9_FOOTPRINT_DIR, KICAD8_3DMODEL_DIR, ...) and the stock data paths say
# nothing about routing behaviour and would bury the real knobs in noise
# inside the GUI, where KiCad sets a dozen of them.
_INSTALL_PREFIX = __import__('re').compile(r'^KICAD\d+_')
_INSTALL_NAMES = frozenset({
    'KICAD_USER_TEMPLATE_DIR', 'KICAD_TEMPLATE_DIR', 'KICAD_STOCK_DATA_HOME',
    'KICAD_DOCUMENTS_HOME', 'KICAD_CONFIG_HOME', 'KICAD_DATA', 'KICAD_PATH',
    'KICAD_RUN_FROM_BUILD_DIR', 'KICAD_ALIAS_SUPPORT',
})


def active_env_knobs() -> dict:
    """{name: value} for every KICAD_*/KRT_* variable set in the environment.

    Installation paths (see _INSTALL_NAMES / KICAD<n>_*) are excluded. Read
    from os.environ LIVE rather than from the import-time snapshot, so a
    harness that sets a knob and calls refresh() is reported accurately.
    """
    out = {}
    for k, v in os.environ.items():
        if not (k.startswith('KICAD') or k.startswith('KRT_')):
            continue
        if _INSTALL_PREFIX.match(k) or k in _INSTALL_NAMES:
            continue
        if _IPC_SESSION.match(k):
            continue
        out[k] = v if len(v) <= 200 else v[:197] + '...'
    return dict(sorted(out.items()))


#: #1302: what a REPLAY must not inherit. A variable that LOCATES something on
#: the recording machine (an interpreter, kicad-cli, a directory) or belongs
#: to a harness (the cloud sweep, a timing ledger, a GUI-gate save log) says
#: nothing about the copper, and replayed on another machine it points at a
#: path that is not there. KICAD_FORCE_COLOR is the console's colour, which
#: the plugin sets in KiCad's process for its Log tab (kicad_routing_plugin/
#: __init__.py): a CLI the GUI runs as a child inherits it, and its recorded
#: line would carry it where the same command typed in a terminal does not.
#: KRT_NO_PCBNEW is the bus step's own (swig_compat.keep_pcbnew_out): the step
#: sets it as it starts, so its line and its stages' never need to say it.
_NOT_REPLAYED = __import__('re').compile(
    r'^(KICAD|KRT)_(\w*PYTHON\w*|CLI(_\w+)?|SWEEP_\w+|\w+_DIR)$')
#: KiCad's IPC session (KICAD_API_SOCKET, KICAD_API_TOKEN): set by KiCad in
#: an IPC plugin's environment and inherited by the child steps the plugin
#: runs. Not a knob: a socket that dies with the session, and a token that is
#: a credential. Neither replayed nor printed on the ENV KNOBS line.
_IPC_SESSION = __import__('re').compile(r'^KICAD_API_\w+$')
_NOT_REPLAYED_NAMES = frozenset({'KICAD_SAVELOG', 'KICAD_IMAGE',
                                 'KRT_CMD_TIMING_LEDGER', 'KICAD_FORCE_COLOR',
                                 'KRT_NO_PCBNEW', 'KICAD_PROGRESS_LINES'})


def is_replay_knob(name: str) -> bool:
    """A KICAD_*/KRT_* knob a replay must reproduce (#1302): not a KiCad
    install path, and not a machine-local or harness variable."""
    if not (name.startswith('KICAD') or name.startswith('KRT_')):
        return False
    if _INSTALL_PREFIX.match(name) or name in _INSTALL_NAMES:
        return False
    return not (_NOT_REPLAYED.match(name) or name in _NOT_REPLAYED_NAMES
                or _IPC_SESSION.match(name))


def replay_env_knobs() -> dict:
    """{name: EXACT value} of the knobs a replay must reproduce (#1302).

    `active_env_knobs` minus the machine-local and harness variables above,
    and with the values whole: that function truncates a long value for the
    log line, and a truncated knob replays a different run. The redo
    recorder writes these as the command's `NAME=value` prefix, which is
    what the routing skill tells an agent to type, so a manifest replays the
    step as it ran instead of the defaults.
    """
    return dict(sorted((k, v) for k, v in os.environ.items()
                       if is_replay_knob(k)))


def env_knobs_line() -> str:
    """One-line, log-greppable inventory of the active knobs."""
    knobs = active_env_knobs()
    if not knobs:
        return "ENV KNOBS: none"
    return "ENV KNOBS: " + ' '.join(f"{k}={v}" for k, v in knobs.items())
