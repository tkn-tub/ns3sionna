"""S4 outdoor large BSS node dropping (Stage 8).

[0980] '4 - Outdoor Large BSS Scenario', STAs location (X=100/Y=0/Z=0):
  "STAs are placed randomly (uniform distribution) within the 19 cell area, at
  a minimum X-Y distance of 10 m from every AP. STA identifies AP from which
  it receives the highest power (based on distance-based pathloss and
  shadowing). STA associates to corresponding AP if the AP does not yet have
  N1 STAs associated to it; if AP already has N1 STAs associated to it then
  this STA is removed from the simulation. This process is repeated until each
  of the 19 APs has exactly N1 STAs associated to it."
  Number of STA: "N=50" / "[N1=50]" (all HEW).

Implementation notes (rule 1: no guessing; rule 2: every number sourced):
  * "uniform within the 19 cell area" = uniform over the UNION of the hexagons
    (rejection sampling: uniform in the bounding box, kept if inside any hex of
    radius R around a cell centre). Hexagon orientation is not fixed by [0980]
    (Figure 9 is an image, not in the text extract) -> the same pointy-top
    convention as drop_s3 (the union area and the uniform marginals do not
    depend on the orientation choice, only the boundary shape does).
  * "minimum X-Y distance of 10 m from every AP" (cfg
    nodes.min_sta_ap_distance_m): candidate xy is rejected when its planar
    distance to ANY of the 19 APs (hexagon centres) is < 10 m.
  * "highest power (based on distance-based pathloss and shadowing)": power =
    min(AP tx power, STA tx power) - PL(d) - shadowing; all APs share the same
    tx power, so the strongest AP = argmin(PL(d) + shadowing).
    PL(d) = the [0980] S4 ITU-UMi NLOS distance-based formula
    (cfg propagation.pathloss_nlos: 36.7*log10(d) + 22.7 + 26.0*log10(fc)),
    d = max(3D-distance, 1), evaluated by the drop_s3 restricted evaluator
    (rule 8: no magic numbers in code). WHY NLOS: [0980] S4 offers a LOS and an
    NLOS variant but does NOT define the LOS/NLOS classification for the
    association decision (no 3D geometry / street layout in the text extract),
    and BOTH variants are strictly monotonic in d with AP-independent constant
    terms for AP-STA links (fixed heights hBS=10 m / hMS=1.5 m, fixed dBP) ->
    the association ranking is provably identical under either variant
    (docs/DECISIONS.md D-stage8-3). NLOS is the conservative street-deployment
    choice; the choice does not affect the dropped topology.
    Shadowing: log-normal, std cfg propagation.shadowing_std_db (5 dB, S1-S3
    convention, assumption), iid per (STA, AP) link, drawn from the same seeded
    rng as the positions (rule 8).
  * Association split X=100/Y=0/Z=0 (cfg nodes.association, [0980] MAC
    Association "[X=100, Y=0, Z=0]"): every STA keeps its strongest AP; no
    2nd/3rd-strongest redistribution pass (Y=Z=0).

All randomness comes from a single explicit numpy.random.default_rng(seed)
(rule 8); same seed -> identical positions/associations.
"""

from __future__ import annotations

import math

import numpy as np

from tgax.nodes.drop import Node  # same dataclass as S1 (pos, role, apartment)
from tgax.nodes.drop_s3 import pathloss_db, point_in_hex


def _sample_stas_in_area(rng: np.random.Generator, centres: np.ndarray,
                         radius: float, min_ap_dist: float, n_stas: int,
                         max_tries_per_sta: int = 10000) -> np.ndarray:
    """Uniform samples over the union of hexagons, >= min_ap_dist (X-Y) from
    every cell centre (rejection sampling; [0980] S4 STAs location)."""
    lo = centres.min(axis=0) - radius
    hi = centres.max(axis=0) + radius
    pts = []
    while len(pts) < n_stas:
        batch = rng.uniform(lo, hi, size=(max_tries_per_sta, 2))
        for x, y in batch:
            if not any(point_in_hex(float(x), float(y), cx, cy, radius)
                       for cx, cy in centres):
                continue
            d_ap = np.linalg.norm(centres - np.array([x, y]), axis=1)
            if np.any(d_ap < min_ap_dist):
                continue  # [0980] S4: minimum X-Y distance of 10 m from every AP
            pts.append((float(x), float(y)))
            if len(pts) == n_stas:
                break
    return np.array(pts, dtype=float)


def drop(cfg: dict, geo: dict, seed: int) -> list[Node]:
    """Drop APs + associated STAs for the S4 scenario. Deterministic in `seed`.

    `geo` is the dict returned by tgax.geometry.outdoor_large_bss.build.
    """
    rng = np.random.default_rng(seed)
    nodes: list[Node] = []

    centres = np.array(geo["cell_centres"], dtype=float)
    n_aps = centres.shape[0]
    ap_h = float(cfg["nodes"]["ap_height_m"]["value"])
    sta_h = float(cfg["nodes"]["sta_height_m"]["value"])
    radius = float(geo["cell_radius_m"])
    min_ap_dist = float(cfg["nodes"]["min_sta_ap_distance_m"]["value"])
    n1 = int(cfg["nodes"]["stas_per_ap"]["value"])

    # APs: one per cell centre, [0980] S4: "Place APs on the center of each
    # hexagon. Antenna height 10 m."
    for i, (cx, cy) in enumerate(centres):
        nodes.append(Node(pos=(float(cx), float(cy), ap_h), role="AP", apartment=i))

    # STAs: [0980] iid-drop-until-full procedure with strongest-AP association.
    formula = cfg["propagation"]["pathloss_nlos"]["value"]
    shadow_std = float(cfg["propagation"]["shadowing_std_db"]["value"])
    fc_ghz = float(cfg["phy"]["carrier_ghz"]["value"])
    # NB: all APs share the same tx power ([0980] Common Parameters), so the
    # strongest-AP decision reduces to argmin(PL + shadowing); no tx power term.

    # [0980] S4: "d = max(3D-distance [m], 1)" — include the AP/STA height
    # difference (hBS = 10 m, hMS = 1.5 m -> dz = 8.5 m) in the link distance.
    dz = sta_h - ap_h

    counts = np.zeros(n_aps, dtype=int)
    sta_xy: list[tuple[float, float]] = []
    sta_ap: list[int] = []  # the AP each STA associated with (PL+shadowing argmin)
    while np.any(counts < n1):
        cand = _sample_stas_in_area(rng, centres, radius, min_ap_dist, n1 * 4)
        for x, y in cand:
            if np.all(counts >= n1):
                break
            d_xy = np.linalg.norm(centres - np.array([x, y]), axis=1)
            d = np.maximum(np.sqrt(d_xy ** 2 + dz ** 2), 1.0)
            pl = np.array([pathloss_db(formula, di, fc_ghz) for di in d])
            shadow = rng.normal(0.0, shadow_std, size=n_aps)
            # strongest AP = highest received power = min(PL + shadowing)
            # (equal tx powers); shadow drawn iid per candidate link.
            best = int(np.argmin(pl + shadow))
            if counts[best] < n1:
                counts[best] += 1
                sta_xy.append((float(x), float(y)))
                sta_ap.append(best)

    for (x, y), ap in zip(sta_xy, sta_ap):
        nodes.append(Node(pos=(x, y, sta_h), role="STA", apartment=ap))

    if not np.all(counts == n1):
        raise RuntimeError(f"S4 drop failed to fill all APs: {counts.tolist()}")
    return nodes