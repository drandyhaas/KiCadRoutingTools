"""Protected nets: routed invariants that later chain steps must not rip (#521).

Length matching and coupled diff-pair routing produce copper whose VALUE is not
just connectivity -- meander trains and coupled P/N geometry embody an
invariant a later generic step cannot reproduce. The allwinner_h3_ddr3 chain
showed the failure: a retry step ran ``--rip-existing-nets '/DDR3 16x1/*'``
with no ``--length-match-group``, ripped the whole matched group, rerouted a
subset at natural length, and left the "matched" board 40/41 nets unmatched
(and one net stranded entirely).

The protection list lives in the sibling ``.kicad_pro`` under a tool-namespaced
key, exactly like the DRC-floor writeback: ``fix_project_for_output`` copies the
input project to each step's output, so protection flows down the chain for
free, and ``copy_board.py`` carries it as a sibling. The GUI keeps the same
namespace on the board itself as well (``tool_records``), because KiCad's own
project save drops what was written into the ``.kicad_pro`` after load; every
reader here takes the newer copy.

    {"kicad_routing_tools": {"protected_nets": {"/DDR3 16x1/SA7": "length-matched", ...}}}

**Policy** (no CLI flag, no GUI control -- deliberate, like the #498 .kicad_dru
auto-read): protection guards against COLLATERAL damage. A net named EXACTLY
(no glob metacharacters) in ``--nets`` or ``--rip-existing-nets`` is being
deliberately targeted and stays rippable; glob matches over protected nets are
filtered with a printed exclusion. Consumers:

  * route.py's ``--rip-existing-nets`` expansion (collateral rip of non-target
    nets) skips protected nets unless exactly named.
  * repair_planes' ``--rip-blocker-nets`` tap rip never selects a
    protected net as a blocker.

**Writers** (engine-side, so the GUI/AI-plan path inherits them): length/time
match groups mark their members 'length-matched'/'time-matched';
batch_route_diff_pairs marks routed coupled pair members 'diff-pair'. Writers
call ``note_protection_candidates``; the per-step persistence happens next to
the DRC-floor writeback (CLI mains, ai_plan executor) via
``consume_protection_candidates`` + ``persist_protected_nets``.
"""
import json
import os
from typing import Dict, Iterable, List, Optional, Set

import tool_records

#: The reasons that record a net's GEOMETRY -- a coupled pair, a matched group:
#: its copper is not redrawn, not even in place. Every other reason (a bus
#: step's nets, its supplies among them) guards the net against a rip alone.
#: MATCHED_LANE: a lane of the bus step that was matched on the finished board
#: (match_lengths); the lock that step set on it is still the step's own.
MATCHED_LANE = 'length-matched bus lane'
MATCHED_REASONS = ('length-matched', 'time-matched', MATCHED_LANE)
GEOMETRY_REASONS = ('diff-pair', *MATCHED_REASONS)

PRO_NAMESPACE = "kicad_routing_tools"
PRO_KEY = "protected_nets"
IMPEDANCE_KEY = "net_impedance"
SNPC_KEY = "same_net_pad_clearance"
POWER_WIDTHS_KEY = "power_widths"
#: The analyze-power-nets skill's classification (power_paths.
#: save_power_analysis): {ref: {'role', 'current_ma'?, 'supply_nets'?,
#: 'input_nets'?, 'notes'?}} for the parts the agent classified, and
#: {net: mA} for the current each net carries. The route step judges which
#: pads of a power net carry current from the roles (power_paths.
#: pads_without_current).
POWER_ROLES_KEY = "power_roles"
NET_CURRENT_KEY = "net_current_ma"
#: #1503: the pairs a route_diff step length-matched P to N, keyed by the P
#: net: {'n': N net, 'tolerance_mm': the skew it matched to, 'source': 'cli'
#: | 'dru' | 'default'} -- what the graders hold a pair to when no
#: .kicad_dru skew rule binds it (`kicad_dru.recorded_intra_pair_rules`).
INTRA_KEY = "intra_pair_tolerance"
#: #1799: the same map carries each AC-coupled chain a route_diff step
#: matched end to end, keyed AC_CHAIN_PREFIX + its pairs joined by '+':
#: {'p_nets': [...], 'n_nets': [...] (each side's nets in lane order),
#: 'bridges': [refs], 'tolerance_mm', 'source'} -- graded end to end
#: (`kicad_dru.recorded_ac_chains`, check_drc). No 'n' key, so the pair
#: reader passes over it.
AC_CHAIN_PREFIX = "ac-chain:"
#: How far apart the nets of a fast link may be, as the skill
#: find-high-speed-nets read it in the datasheets
#: (fast_nets.save_length_groups): {name: {'nets': [net, ...], 'tolerance_mm'
#: or 'tolerance_ps': .., 'within_pairs': True where that holds for the two
#: lines of each pair among them and not for all of them, 'by': [net, ...] the
#: strobe or clock they are read by, 'why': the datasheet}}, in the words of
#: `board_score --length-groups`. The last step of the autorouter draws the
#: nets so (match_lengths).
LENGTH_GROUPS_KEY = "length_groups"
#: The parts that are a card's edge though their pads are not of KiCad's type
#: for it, as the same skill told them by what they are
#: (card_edges.save_card_edges): {ref: {'why': what it is, 'by': who said so}}.
CARD_EDGES_KEY = "card_edges"
#: What the parts and nets of the board are, as an agent found it out
#: (circuit_record.save_circuit): {kind: {'rows': [{field: ..., 'why': ...},
#: ...], 'by': who said so}}, or {kind: {'none': why, 'by': ...}} where the
#: board has none and {kind: {'not known': why, 'by': ...}} where it could not
#: be told. The kinds and their fields: circuit_record.KINDS.
CIRCUIT_KEY = "circuit"

_GLOB_CHARS = set('*?[')

# Process-local accumulators: engines note candidates while routing; the
# writeback site (which knows the output project path) consumes them. One
# routing step runs at a time in both fronts (CLI process / GUI plan step).
_notes: Dict[str, Dict[str, object]] = {}


def _note(key: str, mapping: Dict[str, object]) -> None:
    _notes.setdefault(key, {}).update({k: v for k, v in mapping.items() if k})


def _consume(key: str) -> Dict[str, object]:
    return _notes.pop(key, {})


def note_protection_candidates(mapping: Dict[str, str]) -> None:
    """Record nets this step made protection-worthy (net name -> reason)."""
    _note(PRO_KEY, mapping)


def consume_protection_candidates() -> Dict[str, str]:
    """Return and clear the accumulated candidates (call once per step)."""
    return _consume(PRO_KEY)


def note_impedance_specs(mapping: Dict[str, dict]) -> None:
    """Record per-net impedance declarations from a step routed with
    --impedance: {net: {'ohms': 100, 'differential': True, 'pair_gap': 0.1,
    'coplanar_gap': 0.2}} -- so a later redo (rip/reroute) can recompute the
    SAME widths from the stackup instead of silently rerouting at the step's
    default width. Deliberately the DECLARATION, not the widths: widths go
    stale if the stackup changes, and copper measurement cannot distinguish
    impedance intent from necking nor recover the coplanar declaration at all
    (#486: the pour it assumes may not exist yet)."""
    _note(IMPEDANCE_KEY, mapping)


def impedance_reapplies(spec) -> bool:
    """May a later step recompute widths from this net_impedance record?
    Not from a DECLARE-ONLY one (#1630: `--impedance-declare-only` recorded
    the target ohms of copper the project sized itself, so its widths are the
    project's, never this tool's solve)."""
    return isinstance(spec, dict) and not spec.get('declare_only')


def impedance_graded(spec) -> bool:
    """Does this record carry an impedance promise the shipped copper should
    keep? A solved one (`applied` not False, #906) or a declare-only one
    (#1630); an unapplied plain declaration is intent only."""
    return isinstance(spec, dict) and bool(
        spec.get('declare_only') or spec.get('applied') is not False)


def consume_impedance_specs() -> Dict[str, dict]:
    return _consume(IMPEDANCE_KEY)


def note_power_widths(mapping: Dict[str, float]) -> None:
    """Record the track widths this step was ASKED to give power nets
    (--power-nets / --power-nets-widths, resolved to net names): {net: mm}.
    board_score reads it back and measures the board against it without being
    handed a width file -- disclosed (`net_widths.requested_under`), not
    counted: the router narrows a power route that does not fit and says so."""
    _note(POWER_WIDTHS_KEY, mapping)


def consume_power_widths() -> Dict[str, float]:
    return _consume(POWER_WIDTHS_KEY)


def note_intra_pair_tolerances(mapping: Dict[str, dict]) -> None:
    """Record the pairs this step length-matched and the tolerance each was
    matched to (#1503)."""
    _note(INTRA_KEY, mapping)


def consume_intra_pair_tolerances() -> Dict[str, dict]:
    return _consume(INTRA_KEY)


def persist_intra_pair_tolerances(pro_path: str, mapping: Dict[str, dict],
                                  verbose: bool = True, board=None) -> bool:
    return _persist_map(pro_path, INTRA_KEY, mapping,
                        "Intra-pair tolerances (graded where no .kicad_dru skew "
                        "rule binds the pair)", verbose, board=board)


def read_intra_pair_tolerances(pro_path: str) -> Dict[str, dict]:
    """The recorded intra-pair tolerances for the board beside a .kicad_pro
    ({} when absent)."""
    return _dict_map_from(_namespace(pro_path), INTRA_KEY)


def pro_path_for_board(board_path: str) -> str:
    return os.path.splitext(board_path)[0] + '.kicad_pro'


def _namespace(pro_path: str) -> dict:
    """The records for the board beside ``pro_path``: the newer of the
    project's copy and the board file's (tool_records)."""
    try:
        return tool_records.effective_namespace(pro_path) if pro_path else {}
    except Exception:
        return {}


def _pcb_data_namespace(pcb_data, input_file: Optional[str] = None) -> dict:
    """The records for the board an engine is working on: the LIVE board's
    when the PCBData came from pcbnew (``live_records_provider`` -- what the
    session wrote, saved or not), else the file's: ``input_file`` when the
    caller has one, else PCBData.source_path (#498)."""
    provider = getattr(pcb_data, 'live_records_provider', None)
    if callable(provider):
        try:
            ns = provider()
            if isinstance(ns, dict):
                return ns
        except Exception:
            pass
    path = input_file or getattr(pcb_data, 'source_path', "") or ""
    return _namespace(pro_path_for_board(path)) if path else {}


def _protected_from(ns: dict) -> Dict[str, str]:
    m = (ns or {}).get(PRO_KEY) or {}
    return {str(k): str(v) for k, v in m.items()} if isinstance(m, dict) else {}


def read_protected_nets(pro_path: str) -> Dict[str, str]:
    """Protection map for the board beside a .kicad_pro ({} when absent)."""
    return _protected_from(_namespace(pro_path))


def read_for_pcb_data(pcb_data, input_file: Optional[str] = None) -> Dict[str, str]:
    """Protection map for the board an engine is working on. ``input_file``
    when the caller has one; engines without it (GUI builds PCBData from the
    live board) discover the board file via PCBData.source_path (#498)."""
    return _protected_from(_pcb_data_namespace(pcb_data, input_file))


def _merge_map(ns: dict, key: str, mapping: Dict[str, object]):
    """Merge ``mapping`` into ``ns[key]``; ``(changed, before, after)`` sizes."""
    current = ns.get(key) or {}
    merged = dict(current)
    merged.update(mapping)
    if merged == current:
        return False, len(current), len(merged)
    ns[key] = merged
    return True, len(current), len(merged)


def _persist_map(pro_path: str, key: str, mapping: Dict[str, object],
                 label: str, verbose: bool = True, board=None) -> bool:
    """Merge ``mapping`` into the board's ``key`` record.

    FILE (``board`` None, every CLI): into the project's map, starting from
    the newer of its copy and the board file's (tool_records.load_project) and
    one revision past it. Preserves every other key (plain json round-trip,
    same style as fix_kicad_drc_settings). No-op when the project file does
    not exist (the DRC writeback creates it first; without a project there is
    nothing for later steps to read).

    LIVE (``board`` a pcbnew board, the GUI): into the live board's records,
    which go to its project when it has one and onto the board itself always
    -- the copy KiCad's own save keeps (tool_records). A project-less or
    unsaved board records too: the board copy is where it can."""
    if not mapping:
        return False
    try:
        if board is not None:
            sizes = {}

            def _apply(ns):
                changed, before, after = _merge_map(ns, key, mapping)
                sizes['n'] = (before, after)
                return changed
            changed = tool_records.update_live_namespace(board, _apply)
            if changed and verbose:
                before, after = sizes['n']
                print(f"  {label}: {after} recorded on the board"
                      f" (+{after - before} this step)")
            return changed
        if not pro_path or not os.path.isfile(pro_path):
            return False
        proj = tool_records.load_project(pro_path)
        ns = proj.setdefault(PRO_NAMESPACE, {})
        changed, before, after = _merge_map(ns, key, mapping)
        if not changed:
            return False
        tool_records.stamp_revision(proj)
        with open(pro_path, 'w', encoding='utf-8') as f:
            json.dump(proj, f, indent=2)
        if verbose:
            print(f"  {label}: {after} recorded in {os.path.basename(pro_path)}"
                  f" (+{after - before} this step)")
        return True
    except Exception as e:
        if verbose:
            print(f"  (skipped {label} record: {e})")
        return False


def persist_lap_history(pro_path: str, history: Optional[list],
                        verbose: bool = True, board=None) -> bool:
    """#1807: store the improvement gate's record of the recent route steps'
    trades (improvement_gate.LAP_KEY), REPLACING the previous list -- the
    gate built it from that list plus this step's entry. FILE (``board``
    None) into the project, LIVE into the live board's records, as
    _persist_map. None (the step traded nothing, or no gate ran) is a
    no-op."""
    if not history:
        return False
    from improvement_gate import LAP_KEY
    value = json.loads(json.dumps(history))
    try:
        if board is not None:
            def _apply(ns):
                if ns.get(LAP_KEY) == value:
                    return False
                ns[LAP_KEY] = value
                return True
            changed = tool_records.update_live_namespace(board, _apply)
        else:
            if not pro_path or not os.path.isfile(pro_path):
                return False
            proj = tool_records.load_project(pro_path)
            ns = proj.setdefault(PRO_NAMESPACE, {})
            if ns.get(LAP_KEY) == value:
                return False
            ns[LAP_KEY] = value
            tool_records.stamp_revision(proj)
            with open(pro_path, 'w', encoding='utf-8') as f:
                json.dump(proj, f, indent=2)
            changed = True
        if changed and verbose:
            last = value[-1]
            print(f"  Route-step trade recorded for the next step's gate: "
                  f"lost {len(last['lost'])}, gained {len(last['gained'])} "
                  f"({last.get('verdict')})")
        return changed
    except Exception as e:
        if verbose:
            print(f"  (skipped route-step trade record: {e})")
        return False


def persist_power_analysis(pro_path: Optional[str], roles: Dict[str, dict],
                           currents: Dict[str, float], verbose: bool = True,
                           board=None) -> bool:
    """Store the power analysis (power_paths.save_power_analysis): the
    classified parts under POWER_ROLES_KEY and the net currents under
    NET_CURRENT_KEY, each REPLACING the previous record -- an analysis is
    whole, and a part the agent no longer classifies must not keep an old
    role. FILE (``board`` None) into the project, LIVE into the live board's
    records, as persist_lap_history."""
    value = {POWER_ROLES_KEY: json.loads(json.dumps(roles or {})),
             NET_CURRENT_KEY: json.loads(json.dumps(currents or {}))}

    def _apply(ns):
        changed = False
        for k, v in value.items():
            if ns.get(k) != v:
                ns[k] = v
                changed = True
        return changed
    try:
        if board is not None:
            changed = tool_records.update_live_namespace(board, _apply)
        else:
            if not pro_path or not os.path.isfile(pro_path):
                if verbose:
                    print(f"  (power analysis not recorded: no project file "
                          f"{pro_path!r} beside the board)")
                return False
            proj = tool_records.load_project(pro_path)
            ns = proj.setdefault(PRO_NAMESPACE, {})
            changed = _apply(ns)
            if changed:
                tool_records.stamp_revision(proj)
                with open(pro_path, 'w', encoding='utf-8') as f:
                    json.dump(proj, f, indent=2)
        if changed and verbose:
            print(f"  Power analysis recorded: {len(value[POWER_ROLES_KEY])} "
                  f"classified part(s), {len(value[NET_CURRENT_KEY])} net "
                  f"current(s) (every route step reads them)")
        return changed
    except Exception as e:
        if verbose:
            print(f"  (skipped power analysis record: {e})")
        return False


def _power_analysis_from(ns: dict):
    roles = (ns or {}).get(POWER_ROLES_KEY) or {}
    cur = (ns or {}).get(NET_CURRENT_KEY) or {}
    roles = ({str(k): dict(v) for k, v in roles.items() if isinstance(v, dict)}
             if isinstance(roles, dict) else {})
    currents = {}
    if isinstance(cur, dict):
        for k, v in cur.items():
            try:
                currents[str(k)] = float(v)
            except (TypeError, ValueError):
                pass
    return roles, currents


def read_power_analysis(pro_path: str):
    """(roles, net currents) recorded beside a .kicad_pro, ({}, {}) when none."""
    return _power_analysis_from(_namespace(pro_path))


def read_power_analysis_for_pcb_data(pcb_data, input_file: Optional[str] = None):
    """(roles, net currents) for the board an engine is working on (the same
    discovery rule as read_impedance_for_pcb_data)."""
    return _power_analysis_from(_pcb_data_namespace(pcb_data, input_file))


def persist_length_groups(pro_path: Optional[str], groups: Dict[str, dict],
                          verbose: bool = True) -> bool:
    """Store the groups of nets that a datasheet holds to one another
    (LENGTH_GROUPS_KEY, checked by fast_nets.save_length_groups) into the
    project, REPLACING the previous record: an analysis is whole."""
    value = json.loads(json.dumps(groups or {}))
    if not pro_path or not os.path.isfile(pro_path):
        if verbose:
            print(f"  (length groups not recorded: no project file "
                  f"{pro_path!r} beside the board)")
        return False
    proj = tool_records.load_project(pro_path)
    ns = proj.setdefault(PRO_NAMESPACE, {})
    if (ns.get(LENGTH_GROUPS_KEY) or {}) == value:
        return False
    ns[LENGTH_GROUPS_KEY] = value
    tool_records.stamp_revision(proj)
    with open(pro_path, 'w', encoding='utf-8') as f:
        json.dump(proj, f, indent=2)
    if verbose:
        print(f"  Length groups recorded: {len(value)} (the last step of the "
              f"autorouter draws their nets equally long: match_lengths.py)")
    return True


def read_length_groups_for_pcb_data(pcb_data, input_file: Optional[str] = None
                                    ) -> Dict[str, dict]:
    """The recorded length groups of the board an engine is working on (the
    same discovery rule as read_impedance_for_pcb_data), {} when none."""
    return _dict_map_from(_pcb_data_namespace(pcb_data, input_file),
                          LENGTH_GROUPS_KEY)


def persist_card_edges(pro_path: str, parts: Dict[str, dict],
                       verbose: bool = True, board=None) -> bool:
    """Store the parts that are a card's edge (CARD_EDGES_KEY, checked by
    card_edges.save_card_edges), REPLACING the previous record: the skill
    looks at every part. FILE (``board`` None) into the project, LIVE into
    the open board's records, as persist_deferred_audits."""
    value = json.loads(json.dumps(parts or {}))

    def _apply(ns):
        if (ns.get(CARD_EDGES_KEY) or {}) == value:
            return False
        ns[CARD_EDGES_KEY] = value
        return True
    if board is not None:
        changed = tool_records.update_live_namespace(board, _apply)
    elif not pro_path or not os.path.isfile(pro_path):
        if verbose:
            print(f"  (card edges not recorded: no project file {pro_path!r} "
                  f"beside the board)")
        return False
    else:
        proj = tool_records.load_project(pro_path)
        changed = _apply(proj.setdefault(PRO_NAMESPACE, {}))
        if changed:
            tool_records.stamp_revision(proj)
            with open(pro_path, 'w', encoding='utf-8') as f:
                json.dump(proj, f, indent=2)
    if changed and verbose:
        print(f"  Card edges recorded: {', '.join(sorted(value)) or 'none'} (no "
              f"step lays a via in or between their fingers)")
    return changed


def read_card_edges_for_pcb_data(pcb_data, input_file: Optional[str] = None
                                 ) -> Dict[str, dict]:
    """The recorded card edges of the board an engine is working on (the
    same discovery rule as read_impedance_for_pcb_data), {} when none."""
    return _dict_map_from(_pcb_data_namespace(pcb_data, input_file),
                          CARD_EDGES_KEY)


def persist_circuit(pro_path: str, kinds: Dict[str, Optional[dict]],
                    verbose: bool = True, board=None) -> bool:
    """Store what the parts and nets of the board are (CIRCUIT_KEY, checked
    by circuit_record.save_circuit): each of ``kinds`` REPLACES what was
    recorded of that kind, None takes it back, and a kind not named stays.
    FILE (``board`` None) into the project, LIVE into the open board's
    records, as persist_card_edges."""
    value = json.loads(json.dumps(kinds or {}))

    def _apply(ns):
        was = ns.get(CIRCUIT_KEY) or {}
        now = {k: v for k, v in {**was, **value}.items() if v is not None}
        if now == was:
            return False
        ns[CIRCUIT_KEY] = now
        return True
    if board is not None:
        changed = tool_records.update_live_namespace(board, _apply)
    elif not pro_path or not os.path.isfile(pro_path):
        if verbose:
            print(f"  (what the parts are is not recorded: no project file "
                  f"{pro_path!r} beside the board)")
        return False
    else:
        proj = tool_records.load_project(pro_path)
        changed = _apply(proj.setdefault(PRO_NAMESPACE, {}))
        if changed:
            tool_records.stamp_revision(proj)
            with open(pro_path, 'w', encoding='utf-8') as f:
                json.dump(proj, f, indent=2)
    if changed and verbose:
        said = [f"{k} {len(v['rows'])}" if v and v.get('rows') else
                f"{k} {'taken back' if v is None else 'none' if 'none' in v else 'not known'}"
                for k, v in sorted(value.items())]
        print(f"  What the parts are, on record: {', '.join(said)} (every step "
              f"reads it before any name)")
    return changed


def read_circuit_for_pcb_data(pcb_data, input_file: Optional[str] = None
                              ) -> Dict[str, dict]:
    """What is recorded of the parts and nets of the board an engine is
    working on (the same discovery rule as read_impedance_for_pcb_data), {}
    when nothing is. Read it through circuit_record.on_record."""
    return _dict_map_from(_pcb_data_namespace(pcb_data, input_file),
                          CIRCUIT_KEY)


def persist_deferred_audits(pro_path: str, record: Optional[dict],
                            verbose: bool = True, board=None) -> bool:
    """The audits route steps deferred to the chain's last route step
    (deferred_audits.KEY), REPLACING the previous record: a deferring step
    built it from that record plus its own, and the step that ran the owed
    audits hands {} -- which removes the key. None is a no-op (the step
    neither deferred nor ran anything owed). FILE (``board`` None) into the
    project, LIVE into the live board's records, as persist_lap_history."""
    if record is None:
        return False
    from deferred_audits import KEY
    value = json.loads(json.dumps(record))

    def _apply(ns):
        if (ns.get(KEY) or {}) == value:
            return False
        if value:
            ns[KEY] = value
        else:
            ns.pop(KEY, None)
        return True
    try:
        if board is not None:
            changed = tool_records.update_live_namespace(board, _apply)
        else:
            if not pro_path or not os.path.isfile(pro_path):
                if value and verbose:
                    print("  WARNING: the deferred audits could not be "
                          "recorded (no .kicad_pro beside the output): no "
                          "later step will know it owes them")
                return False
            proj = tool_records.load_project(pro_path)
            changed = _apply(proj.setdefault(PRO_NAMESPACE, {}))
            if changed:
                tool_records.stamp_revision(proj)
                with open(pro_path, 'w', encoding='utf-8') as f:
                    json.dump(proj, f, indent=2)
        if changed and verbose:
            if value:
                print(f"  Deferred audits recorded for the chain's last "
                      f"route step: {value['steps']} step(s), "
                      f"{len(value['nets'])} net(s) to re-grade")
            else:
                print("  Deferred audits: record cleared (run by this step)")
        return changed
    except Exception as e:
        if verbose:
            print(f"  WARNING: the deferred-audits record was not written "
                  f"({type(e).__name__}: {e})")
        return False


def persist_protected_nets(pro_path: str, mapping: Dict[str, str],
                           verbose: bool = True, board=None) -> bool:
    return _persist_map(pro_path, PRO_KEY, mapping,
                        "Protected nets (not ripped by later steps)", verbose,
                        board=board)


def persist_impedance_specs(pro_path: str, mapping: Dict[str, dict],
                            verbose: bool = True, board=None) -> bool:
    return _persist_map(pro_path, IMPEDANCE_KEY, mapping,
                        "Net impedance specs (reapplied on redo)", verbose,
                        board=board)


def persist_power_widths(pro_path: str, mapping: Dict[str, float],
                         verbose: bool = True, board=None) -> bool:
    return _persist_map(pro_path, POWER_WIDTHS_KEY,
                        {k: round(float(v), 4) for k, v in mapping.items()},
                        "Power-net widths (measured by board_score)", verbose,
                        board=board)


def persist_same_net_pad_clearance(pro_path: str, value: float,
                                   verbose: bool = True, board=None) -> bool:
    """Record an ACTIVE (> 0) same-net pad via clearance (#581) so every later
    chain step keeps its vias off same-net pads too. Scalar, not a map: one
    board-wide assembly constraint. No-op for <= 0 (-1 = via-in-pad allowed,
    the default; 0 keeps its legacy stitching-only meaning and, per the
    compat contract, must not change any other step's behavior) or when the
    project file is absent.

    ``board`` (the GUI): into the live board's records instead -- its project
    when it has one and the board itself always, the copy KiCad's own save
    keeps (tool_records), as _persist_map's live branch."""
    if value is None or value <= 0:
        return False
    if board is not None:
        try:
            def _apply(ns):
                if ns.get(SNPC_KEY) == value:
                    return False
                ns[SNPC_KEY] = value
                return True
            changed = tool_records.update_live_namespace(board, _apply)
            if changed and verbose:
                print(f"  Same-net pad via clearance {value:g}mm recorded on "
                      f"the board (later steps keep vias off same-net pads)")
            return changed
        except Exception as e:
            if verbose:
                print(f"  (skipped same-net pad clearance record: {e})")
            return False
    if not pro_path or not os.path.isfile(pro_path):
        return False
    try:
        proj = tool_records.load_project(pro_path)
        ns = proj.setdefault(PRO_NAMESPACE, {})
        if ns.get(SNPC_KEY) == value:
            return False
        ns[SNPC_KEY] = value
        tool_records.stamp_revision(proj)
        with open(pro_path, 'w', encoding='utf-8') as f:
            json.dump(proj, f, indent=2)
        if verbose:
            print(f"  Same-net pad via clearance {value:g}mm recorded in "
                  f"{os.path.basename(pro_path)} (later steps keep vias off "
                  f"same-net pads)")
        return True
    except Exception as e:
        if verbose:
            print(f"  (skipped same-net pad clearance record: {e})")
        return False


def _snpc_from(ns: dict) -> float:
    v = (ns or {}).get(SNPC_KEY)
    return float(v) if isinstance(v, (int, float)) and float(v) > 0 else -1.0


def read_same_net_pad_clearance(pro_path: str) -> float:
    """The persisted #581 clearance, or -1.0 when absent/unreadable."""
    return _snpc_from(_namespace(pro_path))


def read_snpc_for_pcb_data(pcb_data, input_file: Optional[str] = None) -> float:
    """#581 clearance for the board an engine is working on (same discovery
    rule as read_for_pcb_data: input_file, else PCBData.source_path)."""
    return _snpc_from(_pcb_data_namespace(pcb_data, input_file))


def _dict_map_from(ns: dict, key: str) -> Dict[str, dict]:
    m = (ns or {}).get(key) or {}
    return {str(k): dict(v) for k, v in m.items()
            if isinstance(v, dict)} if isinstance(m, dict) else {}


def read_impedance_specs(pro_path: str) -> Dict[str, dict]:
    """Per-net impedance declarations for the board beside a .kicad_pro
    ({} when absent)."""
    return _dict_map_from(_namespace(pro_path), IMPEDANCE_KEY)


def read_impedance_for_pcb_data(pcb_data, input_file: Optional[str] = None) -> Dict[str, dict]:
    return _dict_map_from(_pcb_data_namespace(pcb_data, input_file), IMPEDANCE_KEY)


def _widths_from(ns: dict) -> Dict[str, float]:
    m = (ns or {}).get(POWER_WIDTHS_KEY) or {}
    out: Dict[str, float] = {}
    if isinstance(m, dict):
        for k, v in m.items():
            try:
                out[str(k)] = float(v)
            except (TypeError, ValueError):
                pass
    return out


def read_power_widths(pro_path: str) -> Dict[str, float]:
    """Power-net widths the board's routing steps were asked for
    ({} when none were recorded)."""
    return _widths_from(_namespace(pro_path))


def read_power_widths_for_pcb_data(pcb_data, input_file: Optional[str] = None
                                   ) -> Dict[str, float]:
    """read_power_widths of the board an engine holds, on both fronts."""
    return _widths_from(_pcb_data_namespace(pcb_data, input_file))


# --- #678: pour-served balls are a COMMITMENT, carried down the chain -------
#
# The BGA fanout's pour-direct serves a plane-net ball by fill contact instead
# of a drop via (measured win: 38 rail balls, 18 -> 0 gap vias). That is a
# PROMISE about a pour that a later route step can carve up: the ball's fill
# island gets cut off the sourced region and the refill ships it split. The
# fanout used to record only a per-net COUNT ('pour': n), in a process-local
# report, so no later step could tell WHICH balls were promised. The list now
# lives here, keyed by "REF.PAD" so it survives re-parses and both parse paths:
#
#     {"kicad_routing_tools": {"pour_served_pads":
#         {"U3.E5": {"net": "GND", "layer": "F.Cu", "how": "pour"}, ...}}}
#
# `how` is 'pour' (fill contact at the ball) or 'pour_track' (#652: a short
# same-layer track from the ball into the fill -- the same promise, one track
# longer). The route step's in-run plane finalize reads it back and audits
# every promised ball against the exact fill after routing (pour_promise.py).
# There is deliberately no CLI flag and no GUI control: a promise is a
# commitment, and defending it is default behaviour.
POUR_SERVED_KEY = "pour_served_pads"


def pour_served_key(component_ref: str, pad_number: str) -> str:
    return f"{component_ref}.{pad_number}"


def note_pour_served_pads(mapping: Dict[str, dict]) -> None:
    """Record balls this fanout step promised to serve by fill contact
    ({"REF.PAD": {"net": name, "layer": layer, "how": 'pour'|'pour_track'}})."""
    _note(POUR_SERVED_KEY, mapping)


def consume_pour_served_pads() -> Dict[str, dict]:
    return _consume(POUR_SERVED_KEY)


def persist_pour_served_pads(pro_path: str, mapping: Dict[str, dict],
                             verbose: bool = True, board=None) -> bool:
    return _persist_map(pro_path, POUR_SERVED_KEY, mapping,
                        "Pour-served balls (#678, defended by later route steps)",
                        verbose, board=board)


def read_pour_served_pads(pro_path: str) -> Dict[str, dict]:
    """The promise list for the board beside a .kicad_pro ({} when absent)."""
    return _dict_map_from(_namespace(pro_path), POUR_SERVED_KEY)


def read_pour_served_for_pcb_data(pcb_data, input_file: Optional[str] = None
                                  ) -> Dict[str, dict]:
    """Promise list for the board an engine is working on (same discovery
    rule as read_for_pcb_data: input_file, else PCBData.source_path)."""
    return _dict_map_from(_pcb_data_namespace(pcb_data, input_file),
                          POUR_SERVED_KEY)


# --- the parts qfn_fanout's lattice method laid, carried down the chain --------
#
# A chain fans one part out more than once (a second qfn_fanout step with other
# --nets). The lattice lays every lane of a part at once, so a later step on a
# part it laid must lay nothing: the record is the part's reference, with what
# its lattice laid:
#
#     {"kicad_routing_tools": {"qfn_lattice_parts":
#         {"U1": {"lanes": 28, "out": 28, "stubbed": [], "open": [], "sizes": {...}}}}}
#
# Noted by the engine (qfn_fanout.lattice_method), persisted by each front at
# its step boundary (qfn_fanout's main into the output project; the GUI's
# floor writeback onto the live board), read back through the board's records.
QFN_LATTICE_KEY = "qfn_lattice_parts"


def note_qfn_lattice_parts(mapping: Dict[str, dict]) -> None:
    """Record parts this step's lattice laid ({ref: {...}})."""
    _note(QFN_LATTICE_KEY, mapping)


def consume_qfn_lattice_parts() -> Dict[str, dict]:
    return _consume(QFN_LATTICE_KEY)


def persist_qfn_lattice_parts(pro_path: str, mapping: Dict[str, dict],
                              verbose: bool = True, board=None) -> bool:
    return _persist_map(pro_path, QFN_LATTICE_KEY, mapping,
                        "QFN lattice parts (a later fanout step lays them no more)",
                        verbose, board=board)


def read_qfn_lattice_parts(pro_path: str) -> Dict[str, dict]:
    """The parts the lattice laid, for the board beside a .kicad_pro ({} when none)."""
    return _dict_map_from(_namespace(pro_path), QFN_LATTICE_KEY)


def read_qfn_lattice_parts_for_pcb_data(pcb_data, input_file: Optional[str] = None
                                        ) -> Dict[str, dict]:
    """The parts the lattice laid, for the board an engine is working on (the
    live board's records in the GUI, else input_file / PCBData.source_path)."""
    return _dict_map_from(_pcb_data_namespace(pcb_data, input_file),
                          QFN_LATTICE_KEY)


def qfn_lattice_rung_nets(parts: Dict[str, dict]) -> Set[str]:
    """The nets a QFN lattice's kept rungs put in a net class where they had
    none of their own (each part's qfn_lattice_parts entry: its 'rungs', each
    with its 'members'). A lane already in a class of the board's is not one:
    that class is the board's own. A record written before the members were
    kept names none."""
    out = set()
    for ent in (parts or {}).values():
        for r in (ent or {}).get('rungs') or [] if isinstance(ent, dict) else []:
            if isinstance(r, dict):
                out.update(n for n in r.get('members') or [] if isinstance(n, str))
    return out


def locked_net_names(pcb_data) -> Set[str]:
    """Nets with any KiCad-locked segment or via. The user pinned that copper;
    rip machinery must never strip the net (a partial rip would strand the
    locked fragments). Read straight from the board -- no .kicad_pro entry --
    including copper a via-span step has set aside for a call (#1842,
    `via_span.set_aside`): that copper is still the net's."""
    from via_span import set_aside
    aside = set_aside(pcb_data)
    ids = {s.net_id for s in list(pcb_data.segments) + aside.get('segments', [])
           if getattr(s, 'locked', False)}
    ids |= {v.net_id for v in list(pcb_data.vias) + aside.get('vias', [])
            if getattr(v, 'locked', False)}
    ids.discard(0)
    return {pcb_data.nets[i].name for i in ids
            if i in pcb_data.nets and pcb_data.nets[i].name}


def cached_protection_map(pcb_data, input_file: Optional[str] = None) -> Dict[str, str]:
    """protection_map(), memoized per pcb_data for the in-run rip ladders.

    The phase-3 tap ladder and the blocking analyser consult protection on
    every candidate, and protection_map re-reads the sibling .kicad_pro each
    time. The map cannot change mid-run (the .pro is read-only to the engine
    and locked copper does not move), so one resolve per board is correct.
    """
    m = getattr(pcb_data, '_protection_map_memo', None)
    if m is None:
        m = protection_map(pcb_data, input_file)
        try:
            pcb_data._protection_map_memo = m
        except Exception:
            pass
    return m


def held_net_reasons(pcb_data) -> Dict[str, str]:
    """{net name: `sense:<REF>.<PAD>`} for nets carrying copper a `sense:`
    group holds (#1279, Segment.held_by). Read straight from the board,
    including copper a via-span step has set aside for a call (#1842)."""
    out: Dict[str, str] = {}
    from via_span import HELD_OUTSIDE_SPAN, set_aside
    aside = set_aside(pcb_data)
    for it in (list(pcb_data.segments) + list(pcb_data.vias)
               + aside.get('segments', []) + aside.get('vias', [])):
        held = getattr(it, 'held_by', '')
        if held == HELD_OUTSIDE_SPAN:
            # #1842: a via-span step holds the COPPER it could not lay again;
            # the net's routes on the span stay rippable
            continue
        net = pcb_data.nets.get(it.net_id) if held and it.net_id else None
        if net is not None and net.name:
            out.setdefault(net.name, held)
    return out


def is_sense_reason(reason: Optional[str]) -> bool:
    """A protection reason naming the `sense:` group that holds the net's
    copper (#1279)."""
    return bool(reason) and reason.startswith('sense:')


def never_lifts(reason: Optional[str]) -> bool:
    """A reason no exact-name override lifts: KiCad-locked copper (#1261) and
    copper a `sense:` group holds (#1279) -- naming the net would strip it."""
    return reason == 'locked' or is_sense_reason(reason)


#: The hint for a net whose pre-existing copper a `sense:` group holds.
SENSE_HINT = ("copper held by a `sense:` group (#1279) is never stripped and "
              "has no override; ungroup or rename the group to release it")


def protection_map(pcb_data, input_file: Optional[str] = None) -> Dict[str, str]:
    """Full protection map for a board: the .kicad_pro list, nets whose
    copper a `sense:` group holds (reason: the group's name), and nets with
    KiCad-locked copper. 'locked' wins where several apply. Neither 'locked'
    nor a `sense:` reason has an exact-name override (`never_lifts`). A
    `sense:` reason bars whole-net strips of the net's PRE-EXISTING copper
    only: the in-run ladders rip a routed result, never held copper
    (rip_refusal)."""
    m = read_for_pcb_data(pcb_data, input_file)
    m.update(held_net_reasons(pcb_data))
    m.update({n: 'locked' for n in locked_net_names(pcb_data)})
    return m






def effective_protection_map(pcb_data, input_file: Optional[str] = None
                             ) -> Dict[str, str]:
    """protection_map() minus the nets this run's operator named EXACTLY
    (the stashed rip overrides, `stash_rip_overrides`): the ONE protected set
    a run reads once its main pass has lifted the overrides (#1395). The
    plane finalize's blocker rip-up, its nested sub-runs and the failure hints
    all see the net the main pass made rippable as rippable, instead of
    refusing it as "protected, cannot rip". 'locked' and `sense:` reasons
    have no override (`never_lifts`) and stay in the map."""
    m = protection_map(pcb_data, input_file)
    lifted = rip_override_names(pcb_data)
    if not lifted:
        return m
    return {n: r for n, r in m.items() if never_lifts(r) or n not in lifted}


def _class_chars(body: str) -> Optional[Set[str]]:
    """The characters an fnmatch class body ('P/', ' -!', '--') admits, or
    None when it is too wide to spell one character of a name."""
    chars: Set[str] = set()
    k = 0
    while k < len(body):
        if k + 2 < len(body) and body[k + 1] == '-':
            lo, hi = ord(body[k]), ord(body[k + 2])
            if hi - lo > 1:
                return None
            chars.update(chr(c) for c in range(lo, hi + 1))
            k += 3
        else:
            chars.add(body[k])
            k += 1
    return chars


def single_net_name(pattern: str) -> Optional[str]:
    """The one net name PATTERN can select, or None (#2088).

    A pattern with no glob character is its own name. A pattern that spells
    one name with fnmatch classes -- autoroute's `_glob` form: 'D_[P/]',
    '[--]BAT[T/]', '[ -!]RESE[T/]', '/A[*]' -- names that net exactly too:
    each class holds one character, except that a class in the LAST position
    may also hold '/' and a class in the FIRST position a space, since a net
    name never ends in '/' or starts with a space. '*', '?', a negated class
    or a class that leaves two characters ('D_[PN]') is a real glob: None."""
    if not pattern:
        return None
    if not (_GLOB_CHARS & set(pattern)):
        return pattern
    n = len(pattern)
    tokens = []                       # (chars, is_class)
    i = 0
    while i < n:
        c = pattern[i]
        if c in '*?':
            return None
        if c != '[':
            tokens.append(({c}, False))
            i += 1
            continue
        j = i + 1
        if j < n and pattern[j] == '!':
            return None
        if j < n and pattern[j] == ']':
            j += 1
        while j < n and pattern[j] != ']':
            j += 1
        if j >= n:                    # no closing ']': fnmatch reads a literal '['
            tokens.append(({'['}, False))
            i += 1
            continue
        chars = _class_chars(pattern[i + 1:j])
        if chars is None:
            return None
        tokens.append((chars, True))
        i = j + 1
    name = []
    last = len(tokens) - 1
    for k, (chars, is_class) in enumerate(tokens):
        if is_class:
            if k == last:
                chars = chars - {'/'}
            if k == 0:
                chars = chars - {' '}
        if len(chars) != 1:
            return None
        name.append(next(iter(chars)))
    return ''.join(name)


def exact_names(patterns: Optional[Iterable[str]],
                known_names: Optional[Iterable[str]] = None) -> Set[str]:
    """The names a pattern list spells exactly: naming a net exactly is the
    deliberate-override signal that lifts its protection for this step. A
    single-net class spelling such as autoroute's 'D_[P/]' counts as naming
    'D_P' (`single_net_name`, #2088); a real glob ('D_*', 'D_[PN]') does
    not. A pattern that is one of KNOWN_NAMES (the board's net names) is that
    net, whatever it holds: 'D[3]' then names the bus member and not 'D3', as
    net_queries reads it (#1641)."""
    if not patterns:
        return set()
    known = frozenset(known_names or ())
    names = (p if p in known else single_net_name(p) for p in patterns if p)
    return {n for n in names if n}


def stash_rip_overrides(pcb_data, patterns: Optional[Iterable[str]]) -> Set[str]:
    """Record the exact-name rip overrides on pcb_data so the IN-RUN ladders
    can honor them (run-6 z2 fix). The pre-run filters (--rip-existing-nets /
    --force-reroute) already lift 'user' protection for exactly-named nets,
    but the in-run ladders re-consult cached_protection_map, which still
    lists them -- so the phase-3 tap cascade refused a net the operator had
    explicitly named ('protected_skipped {"phase3 tap cascade":
    {USB_DM_R: user}}' while --rip-existing-nets named it). 'locked' is
    never overridable, here or anywhere."""
    if not patterns:
        return rip_override_names(pcb_data)
    names = exact_names(patterns, {net.name for net in pcb_data.nets.values()})
    if names:
        pcb_data._rip_override_names = set(
            getattr(pcb_data, '_rip_override_names', None) or set()) | names
    return getattr(pcb_data, '_rip_override_names', None) or set()


def rip_override_names(pcb_data) -> Set[str]:
    """The exact-name rip overrides stashed for this run (empty set if none)."""
    return getattr(pcb_data, '_rip_override_names', None) or set()


def negated_net_names(patterns: Optional[Iterable[str]], net_names) -> Set[str]:
    """The nets a step's ``--nets`` patterns NEGATE ('!/RF', '!GND*'): the
    names in ``net_names`` an exclusion pattern matches, read as the step's
    own selection reads them (net_queries.split_net_patterns, so an
    active-low literal such as '!RESET' that names a net is not a
    negation)."""
    if not patterns:
        return set()
    from net_queries import split_net_patterns, net_pattern_matches
    names = {n for n in net_names if n}
    _inc, exc = split_net_patterns(list(patterns), names)
    if not exc:
        return set()
    return {n for n in names if any(net_pattern_matches(n, p, names) for p in exc)}


def stash_hands_off(pcb_data, names: Optional[Iterable[str]]) -> Set[str]:
    """Record the nets this run's ``--nets`` negates on pcb_data (#1621), so
    every pass of the run that picks a net to rip -- the main pass's
    candidacy, the plane finalize's blocker rip-up and the sub-runs that
    share this board -- leaves them alone. A run ledger (RUN_LEDGERS):
    unioned, so a nested sub-run, whose own patterns negate nothing, keeps
    the outer run's set."""
    names = {n for n in (names or ()) if n}
    if names:
        pcb_data._hands_off_names = set(
            getattr(pcb_data, '_hands_off_names', None) or set()) | names
    return getattr(pcb_data, '_hands_off_names', None) or set()


def hands_off_names(pcb_data) -> Set[str]:
    """The nets this run's ``--nets`` negates (stash_hands_off); empty when
    none."""
    return getattr(pcb_data, '_hands_off_names', None) or set()


def rip_refusal(pcb_data, net_id: int, context: str = "in-run rip ladder",
                diff_pair_by_net_id: Optional[Dict] = None) -> Optional[str]:
    """Why the IN-RUN rip machinery must leave `net_id` alone, or None.

    The one predicate for every place a run picks a net to rip as somebody
    else's blocker (#1261): filter_rippable_blockers, and every pick that does
    not go through it -- the via-in-pad decline blame, the N>1 re-analysis
    picks, the stub-swap rescue's swap-blocker rip, the diff-pair graze, probe
    and fallback rips, the victim-priority squatter rip. Same rule as the
    pre-run filters: 'locked' (KiCad-locked copper) never lifts; any other
    reason lifts for a net the operator named exactly (stash_rip_overrides).
    A `sense:` reason (#1279) does not refuse here: these ladders rip a
    routed RESULT, whose removal skips held copper
    (remove_route_from_pcb_data), so the net's routes of this run stay
    rippable -- unless the .kicad_pro also protects the net, whose rule then
    applies as usual.
    A diff pair rips as a unit, so its partner's protection refuses it too.
    A refusal is recorded in PROTECTED_SKIPPED under `context` (JSON_SUMMARY).
    """
    if pcb_data is None:
        return None
    protected = cached_protection_map(pcb_data)
    if not protected:
        return None
    ids = [net_id]
    if diff_pair_by_net_id and net_id in diff_pair_by_net_id:
        _pair = diff_pair_by_net_id[net_id][1]
        ids = [i for i in (getattr(_pair, 'p_net_id', None),
                           getattr(_pair, 'n_net_id', None))
               if i is not None] or ids
    for nid in ids:
        net = pcb_data.nets.get(nid)
        reason = in_run_rip_reason(pcb_data, net.name if net else None)
        if reason:
            PROTECTED_SKIPPED.setdefault(context, {})[net.name] = reason
            return reason
    return None


#: The reason of a net the run routed by a plan made of its nets together
#: (plan_together): the plan is one consistent set, so no ladder of the run
#: rips one net of it for another. It lives in the run's memo alone
#: (protect_planned), never in the project, and naming the net in --nets --
#: which is how the run came to route it -- does not lift it.
PLANNED = 'planned'


def protect_planned(pcb_data, name: str, on: bool = True) -> None:
    """Mark (or unmark) a net as routed by the run's plan, for the run's own
    rip ladders (rip_refusal). A net the board already protects keeps its
    own reason."""
    m = cached_protection_map(pcb_data)
    if on:
        m.setdefault(name, PLANNED)
    elif m.get(name) == PLANNED:
        del m[name]


def in_run_rip_reason(pcb_data, name: Optional[str]) -> Optional[str]:
    """rip_refusal's rule for one net name, without recording it: the reason
    an in-run ladder must not rip the net's routed result, or None."""
    if not name:
        return None
    reason = cached_protection_map(pcb_data).get(name)
    if is_sense_reason(reason):
        reason = _cached_project_reasons(pcb_data).get(name)
    if not reason:
        return None
    if reason not in ('locked', PLANNED) and name in rip_override_names(pcb_data):
        return None
    return reason


#: The bus step's record of a net it tapped or poured, not routed as a member:
#: its lanes are locked copper ('locked' wins in the map), and a router bus's
#: members carry 'router bus'.
BUS_TAPPED = 'bus'


def exchange_refusal(pcb_data, net_id: int) -> Optional[str]:
    """Why a TRANSACTION must leave `net_id`'s routes of this run where they
    stand, or None.

    A transaction is a failed join that asks another net's route of this run
    to move out of its way, and keeps the move only if both nets end joined:
    the rescue's gap exchange (net_rescue) and the cut-piece repair of a pour
    (pour_cut_exchange). It takes only copper this run laid, never the copper
    the step was handed, nor locked or held copper.

    Stricter than rip_refusal: a reason lifts only where the net's route is
    still one the run may draw again --
      - PLANNED (the run's plan kept the route): lifted;
      - BUS_TAPPED on a net with a pour: a net the bus step tapped or poured
        without routing it as a member (the bus step's own copper of it is
        input copper, which no transaction takes): lifted;
      - a `sense:` group on the net: lifted. It holds its own tracks and
        vias, and the maps keep the net's other copper off them; the rest of
        the net, a supply's routes to its loads, moves as any other's;
      - every other reason refuses: 'locked' (a bus lane, or the user's
        lock), 'router bus', a routed diff pair or match group, any user
        reason, and BUS_TAPPED on a net with no pour. No exact-name override
        lifts any of them."""
    net = pcb_data.nets.get(net_id) if pcb_data is not None else None
    if net is None or not net.name:
        return 'unknown net'
    # (a net this very step matched -- length or time, or a routed pair -- is noted here and written to the project
    # only at the step's end: its meanders are as much the match as the project's record would be)
    reason = _notes.get(PRO_KEY, {}).get(net.name) or cached_protection_map(pcb_data).get(net.name)
    if not reason or reason == PLANNED or is_sense_reason(reason):
        return None
    from kicad_parser import pour_zones
    if reason == BUS_TAPPED and any(
            z.net_id == net_id for z in pour_zones(getattr(pcb_data, 'zones', None) or ())):
        return None
    return reason


def _cached_project_reasons(pcb_data) -> Dict[str, str]:
    """The .kicad_pro protection list alone, memoised like
    cached_protection_map (a held net's own project reason, #1279)."""
    m = getattr(pcb_data, '_project_protection_memo', None)
    if m is None:
        m = read_for_pcb_data(pcb_data)
        try:
            pcb_data._project_protection_memo = m
        except Exception:
            pass
    return m




# What the last run's rip filters refused, and why: {context: {net: reason}}.
# The print below is for a human reading a log; a PROGRAM driving the router
# cannot see it, and the router's own failure hint tells that program to retry
# with --rip-existing-nets naming exactly the net that was just refused. A
# caller following that advice loops forever. route.py drains this into
# JSON_SUMMARY['protected_skipped'] so the refusal is machine-readable, and so a
# caller can tell "name it exactly to override" from "locked, no override ever".
PROTECTED_SKIPPED: Dict[str, Dict[str, str]] = {}


def clear_skipped() -> None:
    """Reset the record. route.py calls this once per run."""
    PROTECTED_SKIPPED.clear()


def filter_rippable_names(names: List[str], protected: Dict[str, str],
                          override_patterns: Optional[Iterable[str]] = None,
                          context: str = "rip-up",
                          known_names: Optional[Iterable[str]] = None) -> List[str]:
    """Drop protected names (minus exact-name overrides), printing what was
    excluded and why. Returns the surviving names in input order. A net whose
    reason is 'locked' (KiCad-locked copper) or a `sense:` group (#1279) has
    NO override -- ever (`never_lifts`). KNOWN_NAMES: the board's net names,
    for `exact_names`; NAMES and the protected ones always count as known."""
    if not protected:
        return list(names)
    overrides = exact_names(override_patterns,
                            {*names, *protected, *(known_names or ())})
    kept, blocked = [], []
    for n in names:
        if n in protected and (never_lifts(protected[n]) or n not in overrides):
            blocked.append(n)
        else:
            kept.append(n)
    if blocked:
        PROTECTED_SKIPPED.setdefault(context, {}).update(
            {n: protected[n] for n in blocked})
        by_reason: Dict[str, List[str]] = {}
        for n in blocked:
            by_reason.setdefault(protected[n], []).append(n)
        det = '; '.join(f"{r}: {', '.join(ns[:4])}{'...' if len(ns) > 4 else ''}"
                        for r, ns in sorted(by_reason.items()))
        # The override hint only for the reasons that HAVE one (#1192): a
        # 'locked' net was refused even if the caller named it exactly.
        hints = []
        if any(not never_lifts(r) for r in by_reason):
            hints.append("name a net exactly (no glob) to override"
                         + (" all but 'locked'" if 'locked' in by_reason else "")
                         + (" and `sense:`" if any(map(is_sense_reason, by_reason))
                            else ""))
        if 'locked' in by_reason:
            hints.append("KiCad-locked copper has no override; unlock it in "
                         "the board")
        if any(map(is_sense_reason, by_reason)):
            hints.append(SENSE_HINT)
        print(f"  {len(blocked)} PROTECTED net(s) excluded from {context} ({det})"
              f" -- {'; '.join(hints)}")
    return kept
