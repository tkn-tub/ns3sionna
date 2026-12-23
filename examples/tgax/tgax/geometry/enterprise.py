"""S2 enterprise office-floor generator (Stage 8).

Deterministic scene generation from config/tgax/s2_enterprise.yaml:
  - office grid ([0980] '2 – Enterprise Scenario' Topology: "8 offices (see
    Figure 2)"); each office is a 20x20 m closed room shell (Figure-5 dimension
    labels "20 m / 20 m"), watertight outer-minus-inverted-cavity construction
    (shared tgax.geometry.residential.room_shell, same as S1/S3);
  - offices are adjacent (cfg geometry.office_pitch_m = office_size_m), so the
    shared boundary between two offices carries a double wall (one shell wall
    from each office) — the S1 apartment pattern applied to offices;
  - cubicles are LOGICAL placement regions (cfg geometry.cubicles_per_office =
    64 = 8x8 grid, cfg geometry.cubicles_grid), NOT physical geometry: the
    [0980] S2 penetration term is the statistical 7*W formula over OFFICE walls
    (propagation.pathloss_formula), there is no cubicle-wall term, and Figures
    3/4 are images not in the text extract. The RT scene therefore contains only
    the office shells; cubicle boxes are returned for the node dropper.

Variants: "full" = the S2 scenario from config (8 offices, cfg offices_grid);
"mini" = development smoke scene (cfg geometry.mini: 2 offices, 1x2 grid) — not
an IEEE parameter.

No randomness here (rule 8 applies to the node dropping, tgax.nodes.drop_s2).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from tgax.geometry.residential import room_shell, scene_xml_for_shells


def _grid_from_cfg(cfg: dict, variant: str) -> tuple[list[int], float, float]:
    """Return (offices_grid [rows, cols], office_size_m, wall_thickness_m)."""
    geo = cfg["geometry"]
    if variant == "full":
        grid = [int(v) for v in geo["offices_grid"]["value"]]
    elif variant == "mini":
        grid = [int(v) for v in geo["mini"]["offices_grid"]["value"]]
    else:
        raise ValueError(f"variant must be 'full' or 'mini', got {variant!r}")
    size = float(geo["office_size_m"]["value"])
    thickness = float(geo["wall_thickness_m"]["value"])
    return grid, size, thickness


def _office_origin(k: int, grid: list[int], pitch: float) -> tuple[float, float]:
    """Bottom-left (x, y) of office k on the [rows, cols] grid.

    k is row-major: row = k // cols (along +y), col = k % cols (along +x) —
    the same axis convention as the S1 apartments_grid.
    """
    rows, cols = grid
    row, col = divmod(k, cols)
    return col * pitch, row * pitch


def build(cfg: dict, out_dir, variant: str = "full") -> dict:
    """Generate the S2 scene. Returns the Stage-8 contract dict:

    n_offices, n_cubicles_per_office, n_stas_per_cubicle, office_grid,
    office_size_m, office_pitch_m, cubicles_grid, cubicle_size_m,
    office_boxes [(lo, hi), ...], cubicle_boxes [(lo, hi), ...] (logical),
    ap_positions [(x, y, z), ...] (world), ap_offices [office index per AP],
    meshes [ply paths], scene_xml (path), plus variant/wall_thickness_m/
    office_height_m.
    """
    out = Path(out_dir)
    mesh_dir = out / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)

    grid, size, thickness = _grid_from_cfg(cfg, variant)
    pitch = float(cfg["geometry"]["office_pitch_m"]["value"])
    height = float(cfg["geometry"]["office_height_m"]["value"])
    n_cub = int(cfg["geometry"]["cubicles_per_office"]["value"])
    cub_grid = [int(v) for v in cfg["geometry"]["cubicles_grid"]["value"]]
    n_stas_cub = int(cfg["nodes"]["stas_per_cubicle"]["value"])
    ap_local = cfg["geometry"]["ap_positions_local_m"]["value"]

    rows, cols = grid
    n_offices = rows * cols
    if n_offices != int(cfg["geometry"]["offices"]["value"]):
        # mini variants intentionally use fewer offices than the full scenario
        if variant != "mini":
            raise ValueError(f"grid {grid} gives {n_offices} offices, expected "
                             f"{cfg['geometry']['offices']['value']}")

    cub_size = size / max(cub_grid)  # square cubicles (cub_grid is square)
    if cub_grid[0] * cub_grid[1] != n_cub:
        raise ValueError(f"cubicles_grid {cub_grid} gives {cub_grid[0]*cub_grid[1]} "
                         f"cubicles, expected {n_cub}")

    office_boxes: list[tuple] = []
    cubicle_boxes: list[tuple] = []
    ap_positions: list[tuple] = []
    ap_offices: list[int] = []
    mesh_files: list[str] = []

    for k in range(n_offices):
        ox, oy = _office_origin(k, grid, pitch)
        lo = np.array([ox, oy, -thickness], dtype=float)
        hi = np.array([ox + size, oy + size, height + thickness], dtype=float)
        office_boxes.append(((float(lo[0]), float(lo[1]), float(lo[2])),
                             (float(hi[0]), float(hi[1]), float(hi[2]))))

        # APs at the [0980] fixed local positions, from the office left-bottom.
        for lx, ly, lz in ap_local:
            ap_positions.append((ox + float(lx), oy + float(ly), float(lz)))
            ap_offices.append(k)

        # cubicles: logical [rows, cols] grid inside the office interior.
        for ci in range(cub_grid[0]):
            for cj in range(cub_grid[1]):
                cx0 = ox + cj * cub_size
                cy0 = oy + ci * cub_size
                cubicle_boxes.append(((float(cx0), float(cy0), 0.0),
                                      (float(cx0 + cub_size), float(cy0 + cub_size),
                                       height)))

        shell = room_shell(lo, hi, thickness)
        ply = mesh_dir / f"office_shell_{k:04d}.ply"
        shell.export(str(ply))
        mesh_files.append(f"meshes/office_shell_{k:04d}.ply")

    scene_xml = out / "scene.xml"
    scene_xml.write_text(scene_xml_for_shells(
        mesh_files, thickness, id_prefix="office",
        material_comment="office interior surfaces"))

    return {
        "n_offices": n_offices,
        "n_cubicles_per_office": n_cub,
        "n_stas_per_cubicle": n_stas_cub,
        "office_grid": grid,
        "office_size_m": size,
        "office_pitch_m": pitch,
        "cubicles_grid": cub_grid,
        "cubicle_size_m": cub_size,
        "office_boxes": office_boxes,
        "cubicle_boxes": cubicle_boxes,
        "ap_positions": ap_positions,
        "ap_offices": ap_offices,
        "meshes": [str(out / f) for f in mesh_files],  # mesh_files are out-relative
        "scene_xml": str(scene_xml),
        "variant": variant,
        "wall_thickness_m": thickness,
        "office_height_m": height,
    }