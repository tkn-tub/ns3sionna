"""S4a outdoor large BSS + residential node dropping (Stage 8).

[0980] '4a- Outdoor Large BSS + Residential Scenario', Association:
  "STAs defined by Scenario 1, associate as defined by Scenario 1
   STAs defined by Scenario 4:
   80% associate as defined by Scenario 4
   20% associate with strongest AP from a Residential building"
Management: "It is allowed to assume that all outdoor APs belong to the same
management entity. Each indoor AP belongs to a different management entity".

Implementation notes (rule 1: no guessing; rule 2: every number sourced; the
S4a-specific conventions were decided by the human 2026-12-19 via question
tool — docs/DECISIONS.md D-stage8-4):

  * Outdoor APs: one per hexagon centre of the 7-cell cluster, z = 10 m
    (S4 APs location, inherited by 4a "See Scenario 1 and 4").
  * Indoor APs: one per apartment (S1 APs location: "place AP in random
    xy-locations (uniform distribution) at z = 1.5 m above the floor level of
    the apartment"), xy uniform inside the apartment walls, z = finished floor
    + indoor_ap_height_m (S1 pattern; the shell floor slab is wall_thickness_m
    thick, so the finished floor sits at lo[2] + wall_thickness).
  * Indoor STAs: N = 10 per apartment (S1, human decision 2026-12-18), xy
    uniform inside the walls, z = finished floor + indoor_sta_height_m.
    Association: X = 100 -> every indoor STA associates with the AP of its
    own apartment (S1 Association, inherited by 4a).
  * Outdoor STAs: N = 50 per BSS (S4 Number of STA, inherited by 4a), split
    80/20 per [0980] 4a. Implementation = per-BSS split at dropping time
    (human decision 2026-12-19): each of the 7 BSSs drops 50 outdoor STAs ->
    40 associate per the S4 rule, 10 with the strongest indoor AP of the
    STA's OWN BSS building ("a Residential building" = the building of the
    STA's own BSS; one building per BSS).
      - S4 rule (the 40): candidate xy uniform over the UNION of the 7
        hexagons (rejection sampling, same convention as drop_s4), minimum
        X-Y distance of 10 m from EVERY AP of the scenario (outdoor AND
        indoor — "every AP" in the overlay contains the residential APs;
        implementation choice, D-stage8-4); association = strongest outdoor
        AP by distance-based pathloss + shadowing (cfg
        propagation.outdoor_pathloss_nlos, ITU-UMi NLOS, d = max(3D,1)
        including the 8.5 m AP/STA height difference — same reasoning as
        drop_s4: the association ranking is variant-independent, NLOS is the
        conservative choice); the S4 N1 = 50 cap applies as a CEILING per
        outdoor AP (a candidate whose strongest outdoor AP is already at 50
        is removed, per the S4 text); the per-BSS quota (40) is the fill
        target, NOT "exactly 50 per outdoor AP" — with only 80% of the STAs
        going outdoor, 7 x 50 = 350 outdoor associations are impossible
        (the doc's two statements cannot be satisfied simultaneously; the
        per-BSS quota reading keeps both the 80/20 split and the S4
        strongest-AP + cap mechanics; docs/OPEN_QUESTIONS.md).
      - 20% rule (the 10): same placement rules (uniform in the 7-cell area,
        >= 10 m from every AP); association = strongest INDOOR AP of the
        STA's own BSS building by the S1 pathloss formula (cfg
        propagation.indoor_pathloss_formula) with F = 0 (single-floor
        building) and W = 0 — [0980] 4a does NOT define the outdoor-STA ->
        indoor-AP pathloss ("{indoor/outdoor??}"), so the cross-category
        ranking uses the distance term of the building's own channel model
        (implementation choice, D-stage8-4) — plus shadowing; no capacity
        cap (the doc defines none for the 20% rule).
      - Shadowing: log-normal 5 dB std (cfg propagation.*_shadowing_std_db),
        iid per (STA, AP) link, drawn from the same seeded rng.
  * Node convention (S4a): `apartment` = global apartment index for indoor
    nodes and for outdoor STAs whose serving AP is indoor (the index of the
    serving apartment); -1 for outdoor APs and for outdoor STAs whose serving
    AP is outdoor. `bss` (new optional Node field, default -1) = the BSS
    context: 0..6 for every AP (outdoor AP i -> BSS i; indoor AP of building
    b -> b) and for every outdoor STA (the BSS it was dropped for, i.e. its
    own BSS under the per-BSS split); indoor STAs carry bss = their
    apartment's building index. `serving_ap` (new optional Node field,
    default -1) = the NODE INDEX of the serving AP for the S4-rule outdoor
    STAs (apartment == -1): the association draws shadowing that is not
    stored, so the serving outdoor AP is recorded here (outdoor AP i sits at
    node index i); for all other nodes it stays -1 (the serving AP of indoor
    nodes and indoor-associated outdoor STAs is the AP of `apartment`).

All randomness comes from a single explicit numpy.random.default_rng(seed)
(rule 8); same seed -> identical positions/associations.
"""

from __future__ import annotations

import numpy as np

from tgax.nodes.drop import Node
from tgax.nodes.drop_s3 import pathloss_db, point_in_hex


def _sample_stas_in_area(rng: np.random.Generator, centres: np.ndarray,
                         radius: float, min_ap_dist: float, all_ap_xy: np.ndarray,
                         n_stas: int, max_tries_per_sta: int = 10000) -> np.ndarray:
    """Uniform samples over the union of hexagons, >= min_ap_dist (X-Y) from
    every AP (outdoor AND indoor; [0980] S4 STAs location, applied to all APs
    of the S4a overlay — D-stage8-4). Rejection sampling."""
    lo = centres.min(axis=0) - radius
    hi = centres.max(axis=0) + radius
    pts = []
    while len(pts) < n_stas:
        batch = rng.uniform(lo, hi, size=(max_tries_per_sta, 2))
        for x, y in batch:
            if not any(point_in_hex(float(x), float(y), cx, cy, radius)
                       for cx, cy in centres):
                continue
            d_ap = np.linalg.norm(all_ap_xy - np.array([x, y]), axis=1)
            if np.any(d_ap < min_ap_dist):
                continue
            pts.append((float(x), float(y)))
            if len(pts) == n_stas:
                break
    return np.array(pts, dtype=float)


def drop(cfg: dict, geo: dict, seed: int) -> list[Node]:
    """Drop APs + STAs for the S4a scenario. Deterministic in `seed`.

    `geo` is the dict returned by
    tgax.geometry.outdoor_residential.build.
    """
    rng = np.random.default_rng(seed)
    nodes: list[Node] = []

    centres = np.array(geo["cell_centres"], dtype=float)
    n_aps = centres.shape[0]                      # 7 outdoor BSSs
    ap_h = float(cfg["nodes"]["ap_height_m"]["value"])
    sta_h = float(cfg["nodes"]["sta_height_m"]["value"])
    indoor_ap_h = float(cfg["nodes"]["indoor_ap_height_m"]["value"])
    indoor_sta_h = float(cfg["nodes"]["indoor_sta_height_m"]["value"])
    radius = float(geo["cell_radius_m"])
    min_ap_dist = float(cfg["nodes"]["min_sta_ap_distance_m"]["value"])
    n1 = int(cfg["nodes"]["outdoor_stas_per_bss"]["value"])          # 50 per BSS
    frac_indoor = float(cfg["nodes"]["outdoor_sta_indoor_fraction"]["value"])  # 0.20
    n_indoor_per_bss = int(round(n1 * frac_indoor))                  # 10
    n_outdoor_per_bss = n1 - n_indoor_per_bss                        # 40
    n_stas_apt = int(cfg["nodes"]["stas_per_apartment"]["value"])    # 10

    # --- outdoor APs: one per hexagon centre, z = 10 m ([0980] S4) ----------
    for i, (cx, cy) in enumerate(centres):
        nodes.append(Node(pos=(float(cx), float(cy), ap_h), role="AP",
                          apartment=-1, bss=i))

    # --- indoor APs + indoor STAs (S1 topology, floors = 1) ------------------
    apartment_boxes = geo["apartment_boxes"]
    apartment_building = geo["apartment_building"]
    wall = float(geo["wall_thickness_m"])
    thickness = wall
    n_apartments = len(apartment_boxes)
    for j, (lo, hi) in enumerate(apartment_boxes):
        lo = np.asarray(lo, dtype=float)
        hi = np.asarray(hi, dtype=float)
        lo_xy = lo[:2] + thickness         # interior xy bounds (inside walls)
        hi_xy = hi[:2] - thickness
        if np.any(hi_xy <= lo_xy):
            raise ValueError(f"apartment {j} interior too small for wall thickness {thickness}")
        z_floor = lo[2] + thickness        # finished floor surface

        # AP: uniform xy inside the apartment, z = finished floor + 1.5 m (S1)
        xy = rng.uniform(lo_xy, hi_xy)
        nodes.append(Node(pos=(float(xy[0]), float(xy[1]), float(z_floor + indoor_ap_h)),
                          role="AP", apartment=j, bss=apartment_building[j]))
        # STAs: N = 10 per apartment, uniform xy, z = finished floor + 1.5 m
        for _ in range(n_stas_apt):
            xy = rng.uniform(lo_xy, hi_xy)
            nodes.append(Node(pos=(float(xy[0]), float(xy[1]),
                                   float(z_floor + indoor_sta_h)),
                              role="STA", apartment=j, bss=apartment_building[j]))

    # --- outdoor STAs: 50 per BSS, 80% S4 rule / 20% own-building indoor AP --
    # All AP positions (outdoor + indoor) for the min-distance rejection.
    all_ap_xy = np.array([n.pos[:2] for n in nodes if n.role == "AP"], dtype=float)

    outdoor_formula = cfg["propagation"]["outdoor_pathloss_nlos"]["value"]
    indoor_formula = cfg["propagation"]["indoor_pathloss_formula"]["value"]
    outdoor_shadow = float(cfg["propagation"]["outdoor_shadowing_std_db"]["value"])
    indoor_shadow = float(cfg["propagation"]["indoor_shadowing_std_db"]["value"])
    fc_ghz = float(cfg["phy"]["carrier_ghz"]["value"])
    dz_out = sta_h - ap_h                  # 1.5 - 10 = -8.5 m (S4 3D distance)

    # Indoor AP positions (3D, from the dropped nodes) grouped by building.
    indoor_ap_pos: dict[int, list[tuple[int, np.ndarray]]] = {}
    for n in nodes:
        if n.role == "AP" and n.apartment >= 0:
            indoor_ap_pos.setdefault(n.bss, []).append(
                (n.apartment, np.array(n.pos, dtype=float)))

    outdoor_counts = np.zeros(n_aps, dtype=int)   # S4 N1 = 50 ceiling per AP
    for b in range(n_aps):
        # (i) 40 STAs per the S4 rule: strongest outdoor AP, N1 ceiling.
        placed = 0
        while placed < n_outdoor_per_bss:
            cand = _sample_stas_in_area(rng, centres, radius, min_ap_dist,
                                        all_ap_xy, n_outdoor_per_bss - placed)
            for x, y in cand:
                if placed >= n_outdoor_per_bss:
                    break
                d_xy = np.linalg.norm(centres - np.array([x, y]), axis=1)
                d = np.maximum(np.sqrt(d_xy ** 2 + dz_out ** 2), 1.0)
                pl = np.array([pathloss_db(outdoor_formula, di, fc_ghz) for di in d])
                shadow = rng.normal(0.0, outdoor_shadow, size=n_aps)
                best = int(np.argmin(pl + shadow))
                if outdoor_counts[best] < n1:     # S4: remove STA if AP full
                    outdoor_counts[best] += 1
                    placed += 1
                    # serving_ap = node index of the serving outdoor AP (the
                    # outdoor APs are dropped first, so outdoor AP i sits at
                    # node index i); the shadowing draw is not stored, so this
                    # is the only record of the association (Node.serving_ap).
                    nodes.append(Node(pos=(float(x), float(y), sta_h), role="STA",
                                      apartment=-1, bss=b, serving_ap=best))
                # else: candidate removed (AP already at N1), per the S4 text
        # (ii) 10 STAs with the strongest indoor AP of the own BSS building.
        # [0980] 4a does NOT define the outdoor-STA -> indoor-AP pathloss
        # ("Channel Model: See Scenario 1 and 4 {indoor/outdoor??}" — the doc
        # itself flags the split as open). Implementation choice (D-stage8-4):
        # rank by the S1 formula of the building's own channel model with
        # W = 0 (no wall-traversal bookkeeping for the undefined cross-category
        # link; the distance term decides the ranking) and F = 0 (single-floor
        # building), d = max(3D, 1) per the S1 convention.
        b_aps = indoor_ap_pos[b]
        placed = 0
        while placed < n_indoor_per_bss:
            cand = _sample_stas_in_area(rng, centres, radius, min_ap_dist,
                                        all_ap_xy, n_indoor_per_bss - placed)
            for x, y in cand:
                if placed >= n_indoor_per_bss:
                    break
                d_3d = np.array([np.linalg.norm(np.array([x, y, sta_h]) - ap_pos)
                                 for _, ap_pos in b_aps])
                d = np.maximum(3.0 * d_3d, 1.0)
                pl = np.array([pathloss_db(indoor_formula, di, fc_ghz, w_walls=0.0)
                               for di in d])
                shadow = rng.normal(0.0, indoor_shadow, size=len(b_aps))
                best_local = int(np.argmin(pl + shadow))
                apt, _ = b_aps[best_local]
                placed += 1
                nodes.append(Node(pos=(float(x), float(y), sta_h), role="STA",
                                  apartment=apt, bss=b))

    # sanity: the S4 N1 = 50 ceiling holds; the totals match the 80/20 split
    n_indoor_served = sum(1 for n in nodes if n.role == "STA" and n.apartment >= 0)
    if not np.all(outdoor_counts <= n1):
        raise RuntimeError(f"S4a drop: outdoor AP overfilled: {outdoor_counts.tolist()}")
    if int(outdoor_counts.sum()) != n_aps * n_outdoor_per_bss:
        raise RuntimeError(f"S4a drop: outdoor associations "
                           f"{int(outdoor_counts.sum())} != {n_aps * n_outdoor_per_bss}")
    expected_indoor = n_apartments * n_stas_apt + n_aps * n_indoor_per_bss
    if n_indoor_served != expected_indoor:
        raise RuntimeError(f"S4a drop: indoor-served STAs {n_indoor_served} "
                           f"!= {expected_indoor}")

    return nodes