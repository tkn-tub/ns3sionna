"""S4 outdoor large BSS generator (Stage 8).

Deterministic scene generation from config/tgax/s4_outdoor.yaml:
  - 19-cell hexagonal BSS grid ([0980] '4 - Outdoor Large BSS Scenario':
    "Define a 19 hexagonal grid as in Figure 9", "With ICD = 130m"); cell
    centres on the shared axial hex lattice (tgax.geometry.hexgrid) with
    neighbour spacing = cfg geometry.inter_bss_distance_m (ICD = 130 m);
    cell radius R = ICD/sqrt(3) (hex-grid tiling: neighbour spacing =
    2*apothem, apothem = R*sqrt(3)/2 — the convention [0980] S3 itself uses),
    cfg geometry.bss_radius_m (derived value, assumption);
  - frequency reuse 1 (cfg geometry.reuse): all 19 BSSs co-channel;
  - the RT scene is ONE flat ground slab ("Outdoor street deployment"):
    [0980] S4 prescribes a STATISTICAL channel model (ITU-UMi distance-based
    pathloss + shadowing, no 3D geometry), so the ground plane is the minimal
    bounded RT abstraction — the outdoor parallel of the S3 room shell. The
    slab top is the ground surface z = 0; its extent is the grid extent plus
    one cell radius plus cfg geometry.ground_margin_m on every side (keeps the
    outermost cell centres `margin` beyond the slab edge); material
    cfg geometry.ground_material (asphalt_concrete, assumption).

Variants: "full" = the S4 scenario from config (ground_margin_m from
cfg geometry); "mini" = development smoke scene (cfg geometry.mini: smaller
ground margin, same 19-cell grid) — not an IEEE parameter.

No randomness here (rule 8 applies to the node dropping, Stage 8 task 2).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import trimesh

from tgax.geometry.hexgrid import cell_centres, rings_for_cells

# ITU radio material for the ground slab. [0980] S4 has no material spec
# (statistical channel model); "Outdoor street deployment" -> asphalt street
# surface. Same rationale pattern as the S1/S3 room-shell material (assumption
# A6-style, docs/ASSUMPTIONS.md).
_RADIO_MATERIAL_TYPE = "asphalt_concrete"
_RADIO_MATERIAL_ID = "mat-ground"

_SCENE_VERSION = "2.1.0"  # Mitsuba 3 scene format used by sionna.rt (box.xml pattern)


def _margin_from_cfg(cfg: dict, variant: str) -> float:
    """Ground margin [m] for the variant ('full' -> cfg, 'mini' -> cfg.mini)."""
    geo = cfg["geometry"]
    if variant == "full":
        return float(geo["ground_margin_m"]["value"])
    if variant == "mini":
        return float(geo["mini"]["ground_margin_m"]["value"])
    raise ValueError(f"variant must be 'full' or 'mini', got {variant!r}")


def ground_slab_mesh(lo_xy: np.ndarray, hi_xy: np.ndarray,
                     thickness: float) -> trimesh.Trimesh:
    """Watertight ground slab: box from z = -thickness to z = 0 (ground surface).

    A plain box is watertight with positive volume (outward normals); the top
    face at z = 0 is the reflective ground the RT sanity links see.

    Public since the Stage-8 S4a batch (tgax.geometry.outdoor_residential reuses
    it for the 7-cell overlay scene; same promotion pattern as room_shell /
    point_in_hex / hexgrid; docs/DECISIONS.md D-stage8-4).
    """
    ext_xy = hi_xy - lo_xy
    if np.any(ext_xy <= 0.0) or thickness <= 0.0:
        raise ValueError(f"ground slab extent {ext_xy} / thickness {thickness} not positive")
    slab = trimesh.creation.box(extents=(float(ext_xy[0]), float(ext_xy[1]),
                                         float(thickness)))
    center_xy = (lo_xy + hi_xy) / 2.0
    slab.apply_translation((float(center_xy[0]), float(center_xy[1]),
                            -float(thickness) / 2.0))
    if not slab.is_watertight or slab.volume <= 0.0:
        raise RuntimeError("ground slab failed watertight/positive-volume check (bug)")
    return slab


def build(cfg: dict, out_dir, variant: str = "full") -> dict:
    """Generate the S4 scene. Returns the Stage-8 contract dict:

    n_cells, reuse, cell_centres [(x, y), ...], cell_radius_m,
    inter_bss_distance_m, ground_box (lo, hi), meshes [ply paths],
    scene_xml (path to the Mitsuba XML), plus variant/ground_thickness_m/
    ground_margin_m/ground_material.
    """
    out = Path(out_dir)
    mesh_dir = out / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)

    geo = cfg["geometry"]
    n_cells = int(geo["n_cells"]["value"])
    reuse = int(geo["reuse"]["value"])
    spacing = float(geo["inter_bss_distance_m"]["value"])
    radius = float(geo["bss_radius_m"]["value"])
    thickness = float(geo["ground_thickness_m"]["value"])
    material = str(geo["ground_material"]["value"])
    margin = _margin_from_cfg(cfg, variant)

    if reuse != 1:
        raise ValueError(f"S4 is a reuse-1 scenario ([0980] '4 - Outdoor Large "
                         f"BSS Scenario'), got reuse {reuse}")

    centres = cell_centres(rings_for_cells(n_cells), spacing)
    if centres.shape[0] != n_cells:
        raise RuntimeError(f"hex grid produced {centres.shape[0]} cells, expected {n_cells}")

    # Ground slab: grid extent + one cell radius + margin on every side (the
    # outermost cell CENTRES stay `margin` beyond the slab edge).
    lo_xy = centres.min(axis=0) - radius - margin
    hi_xy = centres.max(axis=0) + radius + margin
    lo = np.array([lo_xy[0], lo_xy[1], -thickness], dtype=float)
    hi = np.array([hi_xy[0], hi_xy[1], 0.0], dtype=float)

    slab = ground_slab_mesh(lo_xy, hi_xy, thickness)
    ply_path = mesh_dir / "ground_slab.ply"
    slab.export(str(ply_path))

    scene_xml = out / "scene.xml"
    scene_xml.write_text(_scene_xml(material, thickness))

    return {
        "n_cells": n_cells,
        "reuse": reuse,
        "cell_centres": [(float(x), float(y)) for x, y in centres],
        "cell_radius_m": radius,
        "inter_bss_distance_m": spacing,
        "ground_box": (lo, hi),
        "meshes": [str(ply_path)],
        "scene_xml": str(scene_xml),
        "variant": variant,
        "ground_thickness_m": thickness,
        "ground_margin_m": margin,
        "ground_material": material,
    }


def _scene_xml(material: str, thickness: float) -> str:
    """Mitsuba 3 XML (sionna.rt loadable). Structure mirrors the S3 generator
    (validated against installed mitsuba 3.9.1 / sionna 2.2.0 in tests/stage8)."""
    return f"""<scene version="{_SCENE_VERSION}">

\t<!-- Materials: ground slab (ITU type from installed sionna.rt
\t     radio_materials.itu.ITU_MATERIALS_PROPERTIES; [0980] S4 has no material
\t     spec -> 'Outdoor street deployment' = asphalt_concrete, assumption) -->
\t<bsdf type="itu-radio-material" id="{_RADIO_MATERIAL_ID}">
\t\t<string name="type" value="{material}"/>
\t\t<float name="thickness" value="{thickness}"/>
\t</bsdf>

\t<!-- Shapes: one flat ground slab spanning the hex-grid extent (top at z=0) -->
\t<shape type="ply" id="ground-slab">
\t\t<string name="filename" value="meshes/ground_slab.ply"/>
\t\t<boolean name="face_normals" value="true"/>
\t\t<ref id="{_RADIO_MATERIAL_ID}" name="bsdf"/>
\t</shape>

</scene>
"""