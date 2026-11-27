"""
Phase 2H-5: persistent search coverage across mission waves. STATUS: IMPLEMENTED / UNTESTED (development-only mode).

A fleet-independent grid of square cells over the search area. Each cell holds the SIMULATED time of its latest
CONFIRMED observation: a lane counts only when it passed the existing imaging rule in _run_search_sweep (far end
reached, a camera frame within 3 s of it, no camera gap during the lane). Planned or assigned lanes, partial lanes,
lanes flown blind and lanes from a wave whose clock is inconsistent are never credited.

Used three ways:
  * ordering: lane_last_seen() gives a lane's STALEST cell (None if any cell was never observed or is flagged by an
    unresolved detection), so SearchSweep can fly never-observed and longest-unobserved lanes first;
  * revisits: the same value seeds the wave's CoverageTracker;
  * evidence: stats() for the campaign record.

Starvation: lanes are ordered by staleness every wave, and crediting only ever moves a cell's time forward, so a lane
skipped for lack of budget is the stalest next time and goes first. Every reachable lane is re-observed whenever the
mission has the resources to fly at least one lane per wave per vehicle strip.

No privileged data: inputs are only the mission's own credited lanes, its own (unresolved) detections and autopilot
simulated time. No ground truth, no spawn schedule.
"""

from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Tuple

SCHEMA_VERSION = 1
Cell = Tuple[int, int]


class CoverageHistoryError(ValueError):
    pass


class CoverageHistory:
    def __init__(self, extent: Tuple[float, float, float, float], cell_m: float = 25.0):
        xmin, xmax, ymin, ymax = (float(v) for v in extent)
        if not (xmin < xmax and ymin < ymax) or not (cell_m > 0 and math.isfinite(cell_m)):
            raise CoverageHistoryError(f"bad coverage extent {extent!r} or cell size {cell_m!r}")
        self.extent = (xmin, xmax, ymin, ymax)
        self.cell_m = float(cell_m)
        self.nx = max(1, int(math.ceil((xmax - xmin) / self.cell_m)))
        self.ny = max(1, int(math.ceil((ymax - ymin) / self.cell_m)))
        self.last: Dict[Cell, float] = {}          # latest confirmed observation (sim s)
        self.count: Dict[Cell, int] = {}
        self.unresolved: Dict[Cell, float] = {}    # cell -> sim time an unresolved detection was recorded there
        self.rejected_lanes = 0

    # ------------------------------------------------------------------ geometry
    def _centre(self, c: Cell) -> Tuple[float, float]:
        return self.extent[0] + (c[0] + 0.5) * self.cell_m, self.extent[2] + (c[1] + 0.5) * self.cell_m

    def cell_of(self, x: float, y: float) -> Optional[Cell]:
        i = int((x - self.extent[0]) // self.cell_m)
        j = int((y - self.extent[2]) // self.cell_m)
        return (i, j) if 0 <= i < self.nx and 0 <= j < self.ny else None

    def lane_cells(self, x: float, y0: float, y1: float, half_width: float) -> List[Cell]:
        """Cells whose CENTRE lies inside the lane's imaged strip (conservative: an edge-clipped cell is not credited)."""
        return self.segment_cells((x, y0), (x, y1), half_width)

    def segment_cells(self, a: Tuple[float, float], b: Tuple[float, float], half_width: float) -> List[Cell]:
        """Cells in an axis-aligned lane; refuse malformed or diagonal geometry."""
        if not all(math.isfinite(v) for v in (*a, *b, half_width)) or half_width <= 0:
            raise CoverageHistoryError("invalid lane geometry")
        vertical = abs(a[0] - b[0]) < 1e-6
        horizontal = abs(a[1] - b[1]) < 1e-6
        if not (vertical or horizontal):
            raise CoverageHistoryError("coverage lane is not axis aligned")
        across, along = (0, 1) if vertical else (1, 0)
        lo, hi = sorted((a[along], b[along]))
        out = []
        for i in range(self.nx):
            for j in range(self.ny):
                centre = self._centre((i, j))
                if abs(centre[across] - a[across]) <= half_width and lo <= centre[along] <= hi:
                    out.append((i, j))
        return out

    # ------------------------------------------------------------------ updates
    def credit_lane(self, x: float, y0: float, y1: float, half_width: float, t_sim: float) -> int:
        """Credit a CONFIRMED observation; times only move forward. Returns the number of cells credited."""
        if t_sim is None or not math.isfinite(t_sim) or half_width <= 0:
            self.rejected_lanes += 1
            return 0
        return self.credit_segment((x, y0), (x, y1), half_width, t_sim)

    def credit_segment(self, a, b, half_width, t_sim):
        if t_sim is None or not math.isfinite(t_sim) or half_width <= 0:
            self.rejected_lanes += 1
            return 0
        cells = self.segment_cells(a, b, half_width)
        for c in cells:
            if t_sim > self.last.get(c, -math.inf):
                self.last[c] = t_sim
            self.count[c] = self.count.get(c, 0) + 1
            flagged = self.unresolved.get(c)
            if flagged is not None and t_sim > flagged:
                del self.unresolved[c]              # looked at again after the flag: the next detection decides
        return len(cells)

    def mark_unresolved(self, position: Tuple[float, float], t_sim: float, radius_cells: int = 1) -> None:
        """A detection whose report never reached the GCS: re-observe its neighbourhood first (it may be re-detected)."""
        c = self.cell_of(*position)
        if c is None:
            return
        for di in range(-radius_cells, radius_cells + 1):
            for dj in range(-radius_cells, radius_cells + 1):
                cc = (c[0] + di, c[1] + dj)
                if 0 <= cc[0] < self.nx and 0 <= cc[1] < self.ny:
                    self.unresolved[cc] = max(self.unresolved.get(cc, -math.inf), float(t_sim))

    # ------------------------------------------------------------------ queries
    def lane_last_seen(self, x: float, y0: float, y1: float, half_width: float) -> Optional[float]:
        """The lane's STALEST cell time; None (= highest priority) if any cell is unobserved or flagged unresolved."""
        return self.segment_last_seen((x, y0), (x, y1), half_width)

    def segment_last_seen(self, a, b, half_width):
        cells = self.segment_cells(a, b, half_width)
        if not cells:
            return None
        times = []
        for c in cells:
            if c in self.unresolved or c not in self.last:
                return None
            times.append(self.last[c])
        return min(times)

    def stats(self, now_sim: Optional[float] = None) -> Dict[str, Any]:
        total = self.nx * self.ny
        out: Dict[str, Any] = {"cells_total": total, "cells_observed": len(self.last),
                               "fraction_observed": round(len(self.last) / total, 4),
                               "cells_never_observed": total - len(self.last),
                               "cells_unresolved": len(self.unresolved), "rejected_lanes": self.rejected_lanes}
        if now_sim is not None and self.last:
            out["oldest_observation_age_s"] = round(now_sim - min(self.last.values()), 1)
        return out

    # ------------------------------------------------------------------ persistence
    def to_dict(self) -> Dict[str, Any]:
        return {"schema_version": SCHEMA_VERSION, "extent": list(self.extent), "cell_m": self.cell_m,
                "last": [[i, j, t] for (i, j), t in sorted(self.last.items())],
                "count": [[i, j, n] for (i, j), n in sorted(self.count.items())],
                "unresolved": [[i, j, t] for (i, j), t in sorted(self.unresolved.items())],
                "rejected_lanes": self.rejected_lanes}

    @classmethod
    def from_dict(cls, d: Mapping[str, Any], expect_extent: Optional[Iterable[float]] = None,
                  now_upper_bound_s: Optional[float] = None) -> "CoverageHistory":
        """Rebuild and VALIDATE persisted state. Any inconsistency raises: never fly on corrupt coverage state."""
        try:
            if int(d["schema_version"]) != SCHEMA_VERSION:
                raise CoverageHistoryError(f"unsupported coverage schema {d['schema_version']!r}")
            h = cls(tuple(d["extent"]), float(d["cell_m"]))
            if expect_extent is not None and tuple(float(v) for v in expect_extent) != h.extent:
                raise CoverageHistoryError(f"coverage extent {h.extent} differs from the mission's {tuple(expect_extent)}")
            for key, target, conv in (("last", h.last, float), ("count", h.count, int), ("unresolved", h.unresolved, float)):
                for row in d.get(key, []):
                    i, j, v = int(row[0]), int(row[1]), conv(row[2])
                    if not (0 <= i < h.nx and 0 <= j < h.ny):
                        raise CoverageHistoryError(f"{key} cell {(i, j)} outside the grid")
                    if isinstance(v, float) and not math.isfinite(v):
                        raise CoverageHistoryError(f"{key} cell {(i, j)} has a non-finite time")
                    if now_upper_bound_s is not None and key != "count" and v > now_upper_bound_s + 5.0:
                        raise CoverageHistoryError(f"{key} cell {(i, j)} time {v} is in the future of {now_upper_bound_s}")
                    target[(i, j)] = v
            h.rejected_lanes = int(d.get("rejected_lanes", 0))
            return h
        except CoverageHistoryError:
            raise
        except (KeyError, TypeError, ValueError, IndexError) as exc:
            raise CoverageHistoryError(f"corrupt coverage history: {exc!r}") from exc
