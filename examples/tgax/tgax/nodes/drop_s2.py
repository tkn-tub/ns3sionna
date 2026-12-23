"""S2 node dropping (Stage 8): fixed ceiling APs + [0980] same-office strongest-RSSI
association.

[0980] '2 – Enterprise Scenario':
  * APs location: "4 APs per office, Installed on the ceiling at: AP1: (x=5,y=5,
    z=3) AP2: (x=15,y=5,z=3) AP3: (x=5,y=15,z=3) AP4: (x=15,y=15,z=3) From the
    left-bottom of each office location." -> AP positions are FIXED (no
    randomness), taken from geo["ap_positions"] (world frame).
  * STAs location: "Placed randomly in a cubicle (x,y) z=1"; Number of STAs:
    "N STAs in each cubicle ... = 4", "64 cubicles per office" -> each cubicle
    holds exactly 4 STAs, xy uniform within the cubicle, z = 1 m.
  * Association: "X% of STAs associate with the AP based on highest RSSI in the
    same office; 100-X% of STAs are not associated. [X=100]" -> every STA joins
    the highest-RSSI AP AMONG THE 4 APs OF ITS OWN OFFICE. RSSI = tx power -
    PL(d) - shadowing; all APs share the tx power, so the strongest AP =
    argmin(PL(d) + shadowing). Intra-office links traverse no office wall, so the
    [0980] S2 "+ 7*W" penetration term is W = 0 for the association decision.
    PL(d) is the [0980] S2 formula evaluated from the config string by the
    restricted evaluator in tgax.nodes.drop_s3 (extended with the W variable).

There is NO per-AP STA cap in S2 (unlike S3's N1): the 4 STAs of each cubicle
simply join their office's strongest AP, so the per-AP counts vary with geometry
and shadowing. Total = n_offices * 64 * 4 STAs.

All randomness comes from a single explicit numpy.random.default_rng(seed)
(rule 8); same seed -> identical positions/associations. The `apartment` field of
a returned Node is the GLOBAL AP index (AP i -> i; an STA -> the index of the AP
it associated with), so tests can group STAs by serving AP and check the
same-office constraint via geo["ap_offices"].
"""

from __future__ import annotations

import numpy as np

from tgax.nodes.drop import Node  # same dataclass as S1/S3 (pos, role, apartment)
from tgax.nodes.drop_s3 import pathloss_db  # restricted formula evaluator (W-aware)


def _office_of_point(office_boxes, pos) -> int:
    """Index of the office whose box contains `pos` (xy inside, z inside)."""
    for k, (lo, hi) in enumerate(office_boxes):
        if all(lo[i] <= pos[i] <= hi[i] for i in range(3)):
            return k
    raise ValueError(f"point {pos} is not inside any office box")


def drop(cfg: dict, geo: dict, seed: int) -> list[Node]:
    """Drop APs + associated STAs for the S2 scenario. Deterministic in `seed`.

    `geo` is the dict returned by tgax.geometry.enterprise.build.
    """
    rng = np.random.default_rng(seed)
    nodes: list[Node] = []

    ap_positions = np.array(geo["ap_positions"], dtype=float)   # (n_aps, 3)
    ap_offices = list(geo["ap_offices"])                        # office per AP
    n_aps = ap_positions.shape[0]
    sta_h = float(cfg["nodes"]["sta_height_m"]["value"])
    n_stas_cub = int(cfg["nodes"]["stas_per_cubicle"]["value"])

    # APs: one Node per fixed ceiling position, apartment = its own global index.
    for i, pos in enumerate(ap_positions):
        nodes.append(Node(pos=(float(pos[0]), float(pos[1]), float(pos[2])),
                          role="AP", apartment=i))

    formula = cfg["propagation"]["pathloss_formula"]["value"]
    shadow_std = float(cfg["propagation"]["shadowing_std_db"]["value"])
    fc_ghz = float(cfg["phy"]["carrier_ghz"]["value"])

    # Group cubicles by office (cubicle_boxes is office-major, matching the
    # office-major ap_positions ordering).
    cubicles_per_office = geo["n_cubicles_per_office"]
    cubicle_boxes = geo["cubicle_boxes"]
    if len(cubicle_boxes) != geo["n_offices"] * cubicles_per_office:
        raise RuntimeError("cubicle_boxes count does not match n_offices * "
                           "n_cubicles_per_office")

    # AP global indices belonging to each office (ap_offices is office-major).
    aps_of_office: dict[int, list[int]] = {k: [] for k in range(geo["n_offices"])}
    for ap_idx, office in enumerate(ap_offices):
        aps_of_office[office].append(ap_idx)

    for k in range(geo["n_offices"]):
        office_aps = aps_of_office[k]
        ap_xyz = ap_positions[office_aps]                       # (4, 3)
        cub_lo = cubicle_boxes[k * cubicles_per_office:(k + 1) * cubicles_per_office]

        for (clo, chi) in cub_lo:
            for _ in range(n_stas_cub):
                # STA xy uniform within the cubicle, z = sta_h ([0980]: z=1).
                x = rng.uniform(clo[0], chi[0])
                y = rng.uniform(clo[1], chi[1])
                pos = (float(x), float(y), sta_h)

                # strongest-RSSI AP within the SAME office (W=0 intra-office).
                d3 = np.linalg.norm(ap_xyz - np.array([x, y, sta_h]), axis=1)
                d = np.maximum(d3, 1.0)
                pl = np.array([pathloss_db(formula, float(di), fc_ghz, w_walls=0.0)
                               for di in d])
                shadow = rng.normal(0.0, shadow_std, size=len(office_aps))
                best_local = int(np.argmin(pl + shadow))
                nodes.append(Node(pos=pos, role="STA",
                                  apartment=int(office_aps[best_local])))

    # sanity: every node is inside its claimed office (same-office association)
    for n in nodes:
        if n.role == "STA":
            office = _office_of_point(geo["office_boxes"], n.pos)
            if ap_offices[n.apartment] != office:
                raise RuntimeError(f"STA {n.pos} associated with an AP of office "
                                   f"{ap_offices[n.apartment]} but lies in office {office}")
    return nodes