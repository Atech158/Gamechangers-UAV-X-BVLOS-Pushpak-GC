"""
Packet delivery ratio with an honest empty case (Phase 2D-FIX). With no packets generated there is no
ratio: it must not read as 100% delivered in a report, nor as 0% lost.
"""

from __future__ import annotations

from typing import Optional

PDR_MEASURED = "MEASURED"
PDR_UNDEFINED = "UNDEFINED_NO_PACKETS"


def pdr_ratio(delivered: int, generated: int) -> Optional[float]:
    return delivered / generated if generated > 0 else None


def pdr_status(generated: int) -> str:
    return PDR_MEASURED if generated > 0 else PDR_UNDEFINED


def format_pdr(delivered: int, generated: int) -> str:
    if generated <= 0:
        return "N/A (no packets generated)"
    return f"{delivered / generated:.3f} ({delivered}/{generated} packets)"
