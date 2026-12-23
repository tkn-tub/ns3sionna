"""S4a outdoor large BSS + residential generator (Stage 8).

Deterministic scene generation from config/tgax/s4a_outdoor_residential.yaml:
  - outdoor part: the S4 hexagonal grid reduced to 7 cells ([0980] '4a- Outdoor
    Large BSS + Residential Scenario': "an overlay of the following Scenario 4,
    with the exception that only 7 cells are included out of the 19"). WHICH 7
    cells: Figure 10 is an image (not in the text extract) -> the centre + 6
    neighbours ring-1 cluster (hexgrid.hex_cells(1), the standard N=7 hex
    cluster), human decision 2026-12-19 (docs/OPEN_QUESTIONS.md);
  - residential part: ONE residential building per BSS ([0980] 4a: "A
    Residential building per each BSS"), centre at a random uniform position
    within ICD/2 = 65 m around the BSS AP ("which center is placed in a random
    uniform position within a radius of ICD/2 around the AP"); building
    topology = S1 with floors=1 ("the Residential building topology is as
    defined in Scenario 1, with the exception that the number of floors is set
    to 1") -> 1 floor x 2x10 apartments = 20 apartments per building (human
    decision 2026-12-19: taken literally; the 100 m footprint can reach into
    neighbouring cells — [0980] is silent on overlap, tolerated + documented);
  - the RT scene is the S4 flat asphalt_concrete ground slab (top z = 0) plus
    one hollow room shell per apartment (shared
    tgax.geometry.residential.room_shell, same construction as S1/S2/S3).

The building centres are the ONLY random element of the scene; they come from
an explicit numpy.random.default_rng(seed) (rule 8), seed default = cfg
geometry.residential.building_seed (convention, docs/DECISIONS.md D-stage8-4).
"random uniform position within a radius" is read as uniform over the DISC
(area-uniform: r = radius*sqrt(U), theta = U*2pi). Same seed -> identical
scene.

Variants: "full" / "mini" differ only in the ground margin (cfg
geometry.mini.ground_margin_m) — the 7-cell grid and the 7 buildings ARE the
scenario and are kept in both variants.

Node dropping (APs/STAs inside the apartments, outdoor STAs in the cell area)
lives in tgax.nodes.drop_s4a (Stage 8 task 2).
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import trimesh

from tgax.geometry.hexgrid import cell_centres, rings_for_cells
from tgax.geometry.outdoor_large_bss import ground_slab_mesh
from tgax.geometry.residential import room_shell

# ITU radio materials. Ground: same as S4 (assumption A22, "Outdoor street
# deployment" -> asphalt street surface). Apartment interiors: same as S1
# (assumption A6: [0980] lumps all interior walls into one 5 dB term, so one
# homogeneous interior material is the faithful RT abstraction). Both types
# verified against the installed sionna.rt radio_materials list.
_RADIO_MATERIAL_GROUND = "asphalt_concrete"
_RADIO_MATERIAL_ID_GROUND = "mat-ground"
_RADIO_MATERIAL_APARTMENT = "plasterboard"
_RADIO_MATERIAL_ID_APARTMENT = "mat-apartment"

_SCENE_VERSION = "2.1.0"  # Mitsuba 3 scene format used by sionna.rt (box.xml pattern)


def _margin_from_cfg(cfg: dict, variant: str) -> float:
    """Ground margin [m] for the variant ('full' -> cfg, 'mini' -> cfg.mini)."""
    geo = cfg["geometry"]
    if variant == "full":
        return float(geo["ground_margin_m"]["value"])
    if variant == "mini":
        return float(geo["mini"]["ground_margin_m"]["value"])
    raise ValueError(f"variant must be 'full' or 'mini', got {variant!r}")


def _building_centres(rng: np.random.Generator, ap_xy: np.ndarray,
                      radius_m: float) -> np.ndarray:
    """Building centres: uniform over the disc of radius `radius_m` around each
    AP ([0980] 4a: "a random uniform position within a radius of ICD/2 around
    the AP"). Area-uniform reading: r = radius*sqrt(U), theta = U*2pi."""
    u = rng.uniform(size=(ap_xy.shape[0], 2))
    r = radius_m * np.sqrt(u[:, 0])
    theta = 2.0 * math.pi * u[:, 1]
    return ap_xy + np.column_stack((r * np.cos(theta), r * np.sin(theta)))


def build(cfg: dict, out_dir, variant: str = "full", seed: int | None = None) -> dict:
    """Generate the S4a scene. Returns the Stage-8 contract dict (S4 keys plus
    the residential keys):

    n_cells, reuse, cell_centres [(x, y), ...], cell_radius_m,
    inter_bss_distance_m, ground_box (lo, hi), meshes [ply paths],
    scene_xml (path to the Mitsuba XML), variant, ground_thickness_m,
    ground_margin_m, ground_material,
    n_buildings, n_apartments, apartment_boxes [(lo, hi), ...],
    building_boxes [(lo, hi), ...], apartment_building [building index per
    apartment], building_centers [(x, y), ...], building_seed, wall_thickness_m.
    """
    out = Path(out_dir)
    mesh_dir = out / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)

    geo = cfg["geometry"]
    res = geo["residential"]
    n_cells = int(geo["n_cells"]["value"])
    reuse = int(geo["reuse"]["value"])
    spacing = float(geo["inter_bss_distance_m"]["value"])
    radius = float(geo["bss_radius_m"]["value"])
    thickness = float(geo["ground_thickness_m"]["value"])
    margin = _margin_from_cfg(cfg, variant)

    if reuse != 1:
        raise ValueError(f"S4a is a reuse-1 scenario ([0980] '4a- Outdoor Large "
                         f"BSS + Residential Scenario' overlays S4), got reuse {reuse}")
    if n_cells != 7:
        raise ValueError(f"S4a uses 7 of the 19 S4 cells ([0980] 4a), got {n_cells}")

    if seed is None:
        seed = int(res["building_seed"]["value"])

    centres = cell_centres(rings_for_cells(n_cells), spacing)
    if centres.shape[0] != n_cells:
        raise RuntimeError(f"hex grid produced {centres.shape[0]} cells, expected {n_cells}")

    # --- residential buildings: S1 topology with floors = 1 -----------------
    n_floors = int(res["floors"]["value"])
    if n_floors != 1:
        raise ValueError(f"S4a buildings have 1 floor ([0980] 4a: 'the number of "
                         f"floors is set to 1'), got {n_floors}")
    rows, cols = (int(v) for v in res["apartments_grid"]["value"])
    apt = [float(v) for v in res["apartment_size_m"]["value"]]  # x, y, z
    wall = float(res["wall_thickness_m"]["value"])
    center_radius = float(res["center_radius_m"]["value"])
    icd = spacing
    if not math.isclose(center_radius, icd / 2.0, rel_tol=0.0, abs_tol=1e-9):
        raise ValueError(f"building centre radius {center_radius} must be ICD/2 = "
                         f"{icd / 2.0} ([0980] 4a)")

    rng = np.random.default_rng(seed)
    b_centres = _building_centres(rng, centres, center_radius)

    n_buildings = n_cells
    n_apts_per_bldg = rows * cols
    apartment_boxes: list[tuple] = []
    building_boxes: list[tuple] = []
    apartment_building: list[int] = []
    mesh_files: list[str] = []
    apt_index = 0

    for b in range(n_buildings):
        cx, cy = b_centres[b]
        # footprint centred on the building centre (axis-aligned, no rotation —
        # assumption, docs/OPEN_QUESTIONS.md): rows along +y, cols along +x
        # (same convention as the S1 apartments_grid).
        fx, fy = cols * apt[0], rows * apt[1]
        blo = np.array([cx - fx / 2.0, cy - fy / 2.0, 0.0], dtype=float)
        bhi = np.array([cx + fx / 2.0, cy + fy / 2.0, n_floors * apt[2]], dtype=float)
        building_boxes.append(((float(blo[0]), float(blo[1]), float(blo[2])),
                               (float(bhi[0]), float(bhi[1]), float(bhi[2]))))
        for r in range(rows):
            for c in range(cols):
                lo = blo + np.array([c * apt[0], r * apt[1], 0.0], dtype=float)
                hi = lo + np.array(apt, dtype=float)
                apartment_boxes.append(((float(lo[0]), float(lo[1]), float(lo[2])),
                                        (float(hi[0]), float(hi[1]), float(hi[2]))))
                apartment_building.append(b)
                shell = room_shell(lo, hi, wall)
                ply = mesh_dir / f"apartment_{apt_index:04d}.ply"
                shell.export(str(ply))
                mesh_files.append(f"meshes/apartment_{apt_index:04d}.ply")
                apt_index += 1

    # --- ground slab (S4 pattern): grid extent + one cell radius + margin ----
    # Extent = bbox of (hex-grid extent + R + margin) UNION (building
    # footprints): the buildings may reach beyond the hex-grid extent (centre
    # within ICD/2 = 65 m of an AP + half the 100x20 m footprint), and the slab
    # must contain every scene object. The building-footprint term already
    # covers the building centres (a footprint contains its centre), so the
    # grid term only needs the AP centres.
    bldg_lo = np.array([bb[0][:2] for bb in building_boxes], dtype=float)
    bldg_hi = np.array([bb[1][:2] for bb in building_boxes], dtype=float)
    lo_xy = np.minimum(centres.min(axis=0) - radius - margin, bldg_lo.min(axis=0))
    hi_xy = np.maximum(centres.max(axis=0) + radius + margin, bldg_hi.max(axis=0))
    lo = np.array([lo_xy[0], lo_xy[1], -thickness], dtype=float)
    hi = np.array([hi_xy[0], hi_xy[1], 0.0], dtype=float)

    slab = ground_slab_mesh(lo_xy, hi_xy, thickness)
    ground_ply = mesh_dir / "ground_slab.ply"
    slab.export(str(ground_ply))

    scene_xml = out / "scene.xml"
    scene_xml.write_text(_scene_xml(thickness, len(mesh_files)))

    return {
        # S4 contract keys
        "n_cells": n_cells,
        "reuse": reuse,
        "cell_centres": [(float(x), float(y)) for x, y in centres],
        "cell_radius_m": radius,
        "inter_bss_distance_m": spacing,
        "ground_box": (lo, hi),
        # residential keys
        "n_buildings": n_buildings,
        "n_apartments": len(apartment_boxes),
        "apartment_boxes": apartment_boxes,
        "building_boxes": building_boxes,
        "apartment_building": apartment_building,
        "building_centers": [(float(x), float(y)) for x, y in b_centres],
        "building_seed": seed,
        "wall_thickness_m": wall,
        # shared keys
        "meshes": [str(ground_ply)] + [str(out / f) for f in mesh_files],
        "scene_xml": str(scene_xml),
        "variant": variant,
        "ground_thickness_m": thickness,
        "ground_margin_m": margin,
        "ground_material": _RADIO_MATERIAL_GROUND,
    }


def _scene_xml(thickness: float, n_apartments: int) -> str:
    """Mitsuba 3 XML (sionna.rt loadable): ground slab (asphalt_concrete) +
    one apartment shell (plasterboard) per mesh file. A custom XML is needed
    because the scene carries TWO radio materials (residential.scene_xml_for_
    shells emits a single shared material). Structure mirrors the S1/S3/S4
    generators (validated against installed mitsuba 3.9.1 / sionna 2.2.0)."""
    apt_shapes = "\n".join(
        f'\t<shape type="ply" id="apt-{i:04d}">\n'
        f'\t\t<string name="filename" value="meshes/apartment_{i:04d}.ply"/>\n'
        f'\t\t<boolean name="face_normals" value="true"/>\n'
        f'\t\t<ref id="{_RADIO_MATERIAL_ID_APARTMENT}" name="bsdf"/>\n'
        f"\t</shape>"
        for i in range(n_apartments)
    )
    return f"""<scene version="{_SCENE_VERSION}">

\t<!-- Materials: ground slab (ITU type from installed sionna.rt
\t     radio_materials.itu.ITU_MATERIALS_PROPERTIES; [0980] S4/S4a has no
\t     material spec -> 'Outdoor street deployment' = asphalt_concrete,
\t     assumption A22) and apartment interiors (plasterboard, assumption A6
\t     pattern: [0980] lumps interior walls into one 5 dB term) -->
\t<bsdf type="itu-radio-material" id="{_RADIO_MATERIAL_ID_GROUND}">
\t\t<string name="type" value="{_RADIO_MATERIAL_GROUND}"/>
\t\t<float name="thickness" value="{thickness}"/>
\t</bsdf>
\t<bsdf type="itu-radio-material" id="{_RADIO_MATERIAL_ID_APARTMENT}">
\t\t<string name="type" value="{_RADIO_MATERIAL_APARTMENT}"/>
\t\t<float name="thickness" value="{thickness}"/>
\t</bsdf>

\t<!-- Shapes: one flat ground slab spanning the 7-cell hex-grid extent
\t     (top at z=0) + one hollow room shell per apartment ([0980] 4a: S1
\t     topology with floors = 1) -->
\t<shape type="ply" id="ground-slab">
\t\t<string name="filename" value="meshes/ground_slab.ply"/>
\t\t<boolean name="face_normals" value="true"/>
\t\t<ref id="{_RADIO_MATERIAL_ID_GROUND}" name="bsdf"/>
\t</shape>

{apt_shapes}

</scene>
"""