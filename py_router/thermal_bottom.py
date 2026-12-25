"""Lowest copper layer of a board, used as a solid GND thermal plane.

The layer is the last copper layer in the board stack. Its KiCad name is
read from that stack and is not assumed to be B.Cu.
"""
from __future__ import annotations

from typing import Iterable, List, Optional, Sequence


def thermal_layer(pcb) -> Optional[str]:
    """Lowest copper layer name from the board stack, or None."""
    copper = list(getattr(getattr(pcb, 'board_info', None), 'copper_layers', None) or [])
    return copper[-1] if copper else None


def top_layer(pcb) -> Optional[str]:
    copper = list(getattr(getattr(pcb, 'board_info', None), 'copper_layers', None) or [])
    return copper[0] if copper else None


def drop_thermal_layer(pcb, layers: Optional[Sequence[str]]) -> List[str]:
    """Routing layers with the thermal layer removed."""
    thermal = thermal_layer(pcb)
    src = list(layers) if layers is not None else list(
        getattr(pcb.board_info, 'copper_layers', None) or [])
    if not thermal:
        return src
    return [L for L in src if L != thermal]


def footprint_on_thermal(fp, pcb) -> bool:
    thermal = thermal_layer(pcb)
    return bool(thermal) and getattr(fp, 'layer', None) == thermal
