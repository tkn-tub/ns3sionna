"""Seeded node dropping (Stage 2).

One AP per apartment ([0980] '1 - Residential Scenario': "In each apartment, place
AP in random xy-locations (uniform distribution) at z = 1.5 m above the floor level
of the apartment") plus N STAs per apartment (cfg nodes.stas_per_apartment, N = 10
per human decision 2026-12-18). Same placement rule for STAs (z = cfg
nodes.sta_height_m).

All randomness comes from a single explicit numpy.random.default_rng(seed) (rule 8);
same seed -> identical positions, different seed -> different positions. Geometry
parameters (apartment boxes, wall thickness) come from the geo dict returned by
tgax.geometry.residential.build; counts/heights from cfg. No magic numbers.

Nodes stand on the finished floor: z = apartment floor level + wall thickness +
antenna height (the structural floor slab is `wall_thickness_m` thick; [0980]
measures the 1.5 m "above the floor level of the apartment", i.e. above the
surface the node stands on). xy is uniform within the apartment interior (inside
the walls), consistent with cfg nodes.node_placement.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Node:
    """A dropped node. `pos` is (x, y, z) in metres (world frame of the scene).

    `pos` is a plain tuple of floats (not an ndarray) so that position lists
    compare with scalar `==` (the Stage-2 contract test does
    ``[n.pos for n in a] == [n.pos for n in b]``, which is ambiguous for
    element-wise ndarray comparison). Convert with ``np.array(node.pos)`` when
    vectorised math is needed downstream.

    `bss` (optional since the Stage-8 S4a batch, default -1 = "not assigned")
    carries the BSS/building context for the S4a overlay: 0..6 for every AP
    (outdoor AP i -> BSS i; indoor AP of building b -> b) and for every outdoor
    STA (the BSS it was dropped for); indoor STAs carry their apartment's
    building index. The S1/S2/S3/S4 droppers leave it at the default (their
    scenarios have a single BSS family); docs/DECISIONS.md D-stage8-4.

    `serving_ap` (optional since the Stage-8 S4a batch, default -1 = "not
    recorded") is the NODE INDEX of the serving AP for the S4a outdoor STAs
    dropped per the S4 rule (apartment == -1): the association draws shadowing
    that is not stored, so the serving outdoor AP is not recoverable from the
    position alone and is recorded here (outdoor AP i sits at node index i).
    For every other node it stays -1: the serving AP of indoor nodes and of
    indoor-associated outdoor STAs is the AP of `apartment` (each apartment has
    exactly one AP), and APs have no serving AP. The S1/S2/S3/S4 droppers leave
    it at the default; docs/DECISIONS.md D-stage8-4.
    """

    pos: tuple  # (x, y, z) floats, metres
    role: str  # "AP" | "STA"
    apartment: int  # index into geo["apartment_boxes"] (-1: none / outdoor)
    bss: int = -1  # BSS/building index; -1 = not assigned (see class docstring)
    serving_ap: int = -1  # node index of the serving AP (S4a S4-rule STAs); -1 = not recorded


def drop(cfg: dict, geo: dict, seed: int) -> list[Node]:
    """Drop APs and STAs for every apartment. Deterministic in `seed`."""
    rng = np.random.default_rng(seed)

    n_aps = int(cfg["nodes"]["aps_per_apartment"]["value"])
    n_stas = int(cfg["nodes"]["stas_per_apartment"]["value"])
    ap_h = float(cfg["nodes"]["ap_height_m"]["value"])
    sta_h = float(cfg["nodes"]["sta_height_m"]["value"])
    thickness = float(geo["wall_thickness_m"])

    nodes: list[Node] = []
    for i, (lo, hi) in enumerate(geo["apartment_boxes"]):
        lo = np.asarray(lo, dtype=float)
        hi = np.asarray(hi, dtype=float)
        # interior xy bounds (inside the walls)
        lo_xy = lo[:2] + thickness
        hi_xy = hi[:2] - thickness
        if np.any(hi_xy <= lo_xy):
            raise ValueError(f"apartment {i} interior too small for wall thickness {thickness}")
        z_floor = lo[2] + thickness  # finished floor surface

        for k in range(n_aps):
            xy = rng.uniform(lo_xy, hi_xy)
            nodes.append(Node(pos=(float(xy[0]), float(xy[1]), float(z_floor + ap_h)),
                              role="AP", apartment=i))
        for k in range(n_stas):
            xy = rng.uniform(lo_xy, hi_xy)
            nodes.append(Node(pos=(float(xy[0]), float(xy[1]), float(z_floor + sta_h)),
                              role="STA", apartment=i))
    return nodes