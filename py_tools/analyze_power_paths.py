#!/usr/bin/env python3
"""
AI-powered power path analysis for KiCad PCB files.

This module provides functions to:
1. Extract component information for AI analysis
2. Accept AI classifications of component roles
3. Trace current paths from sinks to sources
4. Output nets that carry significant current
5. Record the analysis for the route step (save_power_analysis)

The classification and tracing live in the engine (py_router/power_paths.py)
and are re-exported here unchanged: the route step reads the same code to
judge which pads of a power net carry current, so the skill and the router
cannot disagree about it.

Usage:
    from analyze_power_paths import (
        extract_components_for_analysis,
        classify_component,
        trace_power_paths,
        get_power_net_recommendations,
        save_power_analysis,
    )
"""

from __future__ import annotations

#: #937 registry: which door(s) show this tool, and whether it changes
#: the board. Read by krt_registry.py -- by AST, never imported.
KRT_TOOL = {'scope': ['routing'], 'kind': 'instrument'}

import _path  # noqa: F401  (#522: makes ../py_router importable)

from typing import Dict, List, Tuple

from kicad_parser import parse_kicad_pcb, PCBData
# Re-exported, not re-implemented: the engine's power analysis core (and,
# through it, net_queries' pin-level power predicates, #705).
from power_paths import (  # noqa: F401  (public re-exports)
    POWER_PIN_KEYWORDS, is_power_pin, is_ground_net_name, is_power_net_name,
    ComponentRole, ComponentInfo, PowerPath,
    extract_components_for_analysis, _auto_classify_component,
    get_components_needing_analysis, classify_component,
    _GROUND_PIN_PREFIXES, _SUPPLY_FUNCTION_TOKENS, _is_supply_pad, _is_connected,
    _supply_nets, _regulator_terminals, root_regulator_warnings,
    _pass_through_links, joined_input_warnings, trace_power_paths,
    classified_parts_without_nets, net_currents_ma, get_power_net_recommendations,
    current_to_width_mm,
    SIGNAL_PINTYPES, pad_is_signal_pin, nets_that_may_carry_current,
    pad_current_reason, apply_power_roles, power_role_records,
    save_power_analysis, load_power_analysis, classified_components,
    pads_without_current)


def format_analysis_report(pcb_data: PCBData,
                          components: Dict[str, ComponentInfo],
                          paths: List[PowerPath],
                          recommendations: Dict[str, float]) -> str:
    """
    Format a human-readable analysis report.
    """
    lines = []
    lines.append("=" * 70)
    lines.append("POWER PATH ANALYSIS REPORT")
    lines.append("=" * 70)

    # Component summary
    lines.append("\n## Component Classification Summary\n")
    role_counts = {}
    for comp in components.values():
        role_counts[comp.role] = role_counts.get(comp.role, 0) + 1

    for role, count in sorted(role_counts.items(), key=lambda x: x[0].value):
        lines.append(f"  {role.value}: {count} components")

    # Power sources
    lines.append("\n## Power Sources\n")
    for comp in components.values():
        if comp.role == ComponentRole.POWER_SOURCE:
            lines.append(f"  {comp.ref}: {comp.value}")
            if comp.notes:
                lines.append(f"    Notes: {comp.notes}")

    # Current sinks
    lines.append("\n## Current Sinks (ICs requiring power)\n")
    for comp in components.values():
        if comp.role == ComponentRole.CURRENT_SINK:
            current_str = f"{comp.current_rating_ma}mA" if comp.current_rating_ma else "unknown"
            lines.append(f"  {comp.ref}: {comp.value} ({current_str})")

    lost = classified_parts_without_nets(components)
    if lost:
        lines.append("\n## Classified parts that reach no power net\n")
        lines.append(f"  {', '.join(sorted(lost))} -- they contribute no width; "
                     f"name their nets with classify_component(..., supply_nets=[...])")

    # Power paths
    lines.append("\n## Traced Power Paths\n")
    for i, path in enumerate(paths[:20], 1):  # Limit to first 20
        lines.append(f"  Path {i}: {path.source_component} -> {path.sink_component}")
        lines.append(f"    Current: {path.estimated_current_ma:.0f}mA")
        lines.append(f"    Nets: {' -> '.join(path.nets_in_path)}")
        if path.components_in_path:
            lines.append(f"    Via: {', '.join(path.components_in_path)}")

    if len(paths) > 20:
        lines.append(f"  ... and {len(paths) - 20} more paths")

    # Recommendations
    lines.append("\n## Power Net Recommendations\n")
    lines.append("  Net Name                          | Width (mm)")
    lines.append("  " + "-" * 50)
    for net_name, width in sorted(recommendations.items()):
        lines.append(f"  {net_name:35} | {width:.2f}")

    # Command line
    lines.append("\n## Routing Configuration\n")
    nets = list(recommendations.keys())
    widths = [recommendations[n] for n in nets]
    nets_str = ' '.join(f'"{n}"' for n in nets)
    widths_str = ' '.join(f'{w}' for w in widths)
    lines.append(f'  --power-nets {nets_str}')
    lines.append(f'  --power-nets-widths {widths_str}')

    lines.append("\n" + "=" * 70)

    return '\n'.join(lines)


# Main entry point for interactive use
def analyze_pcb(filepath: str) -> Tuple[Dict[str, ComponentInfo], PCBData]:
    """
    Load a PCB file and extract components for analysis.

    Returns (components, pcb_data) tuple.
    Use get_components_needing_analysis() to find which components need AI classification.
    """
    print(f"Loading {filepath}...")
    pcb_data = parse_kicad_pcb(filepath)
    print(f"Extracting components...")
    components = extract_components_for_analysis(pcb_data)

    # Summary
    auto_classified = sum(1 for c in components.values() if c.role != ComponentRole.UNKNOWN)
    needs_analysis = sum(1 for c in components.values() if c.role == ComponentRole.UNKNOWN)

    print(f"Found {len(components)} components:")
    print(f"  Auto-classified: {auto_classified}")
    print(f"  Needs AI analysis: {needs_analysis}")

    return components, pcb_data


if __name__ == "__main__":
    import argparse

    # A REAL parser, not a hand-rolled `Usage:` print: `--help` used to be read
    # as the board FILENAME, so this answered a capability probe with
    # `FileNotFoundError: '--help'` (#937). See kicad_parser.py's `__main__`
    # for the same fix and why it matters.
    _ap = argparse.ArgumentParser(
        description="Classify components by power role and report the ones "
                    "that still need analysis.")
    _ap.add_argument('pcb_file', help='the .kicad_pcb to analyze')
    _a = _ap.parse_args()

    components, pcb_data = analyze_pcb(_a.pcb_file)

    # Show components needing analysis
    unknown = get_components_needing_analysis(components)
    if unknown:
        print(f"\nComponents needing AI analysis:")
        for comp in unknown[:10]:
            print(f"  {comp.ref}: {comp.value} ({comp.pad_count} pins)")
        if len(unknown) > 10:
            print(f"  ... and {len(unknown) - 10} more")
