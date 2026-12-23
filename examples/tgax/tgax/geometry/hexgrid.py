"""Hexagonal BSS grid helpers (shared by the S3/S4 scene generators).

Axial-coordinate hex lattice: cell centres with nearest-neighbour distance
exactly `spacing` metres (flat-top orientation: x = spacing*(q + r/2),
y = spacing*sqrt(3)/2*r). Ring n around the centre cell holds 1 + 3n(n+1)
cells (hexagonal numbers: 1, 7, 19, 61, ...), matching the [0980] S3
"19 cell area" (reuse 1) / "61 cell area" (reuse 3) and the S4 "19 hexagonal
grid" counts.

Extracted from tgax.geometry.indoor_small_bss (Stage 8, S4 batch) so S3 and
S4 share ONE lattice implementation; the code is unchanged apart from the
module move (S3 tests stay green — see docs/DECISIONS.md D-stage8-3).
"""

from __future__ import annotations

import math

import numpy as np


def hex_cells(n_rings: int) -> list[tuple[int, int]]:
    """Axial coordinates of all cells within `n_rings` rings of the centre cell.

    ring 0 -> 1 cell, 1 -> 7, 2 -> 19, 3 -> 61 (hexagonal numbers), matching
    [0980] S3 "19 cell area" (reuse 1) / "61 cell area" (reuse 3) and [0980]
    S4 "19 hexagonal grid".
    """
    cells: list[tuple[int, int]] = []
    for q in range(-n_rings, n_rings + 1):
        r_lo = max(-n_rings, -q - n_rings)
        r_hi = min(n_rings, -q + n_rings)
        for r in range(r_lo, r_hi + 1):
            cells.append((q, r))
    return cells


def cell_centres(n_rings: int, spacing: float) -> np.ndarray:
    """(x, y) centres of the hex grid; neighbour distance == `spacing`.

    Flat-top orientation: x = spacing * (q + r/2), y = spacing * sqrt(3)/2 * r.
    """
    pts = []
    for q, r in hex_cells(n_rings):
        x = spacing * (q + r / 2.0)
        y = spacing * (math.sqrt(3.0) / 2.0) * r
        pts.append((x, y))
    return np.array(pts, dtype=float)


def rings_for_cells(n_cells: int) -> int:
    """Smallest n with 1 + 3n(n+1) >= n_cells (hexagonal number)."""
    n = 0
    while 1 + 3 * n * (n + 1) < n_cells:
        n += 1
    return n