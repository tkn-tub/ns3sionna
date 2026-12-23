"""S3 indoor small BSS generator (Stage 8).

Deterministic scene generation from config/tgax/s3_indoor_small_bss.yaml:
  - hexagonal BSS grid ([0980] '3 - Indoor Small BSSs Scenario': "a hexagonal BSS
    layout is considered with a frequency reuse pattern", "BSSs are placed in a
    regular and symmetric grid"); cell centres on an axial hex lattice with
    neighbour spacing = cfg geometry.inter_bss_distance_m (ICD = 2*h,
    h = sqrt(R^2 - R^2/4) per [0980]);
  - reuse 3 (the [0980] default setting) covers the 61-cell area; reuse 1 the
    19-cell area (cfg geometry.reuse3_cells / reuse1_cells);
  - the RT scene shell is ONE hollow room (outer box minus inverted inner cavity,
    same watertight construction as tgax.geometry.residential.room_shell)
    spanning the grid extent plus cfg geometry.room_margin_m, height
    cfg geometry.room_height_m. [0980] S3 prescribes a STATISTICAL channel model
    (TGac D NLOS + distance-based pathloss + 5 dB shadowing, no 3D geometry), so
    the room shell is the minimal bounded RT abstraction; the perimeter stays
    `room_margin_m` away from the outermost cell centres.

Variants: "full" = the S3 scenario from config (reuse from cfg geometry.reuse);
"mini" = development smoke scene (cfg geometry.mini: reuse 1 = 19 cells, smaller
margin) — not an IEEE parameter.

No randomness here (rule 8 applies to the node dropping, Stage 8 task 2).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import trimesh

from tgax.geometry.hexgrid import cell_centres, rings_for_cells
from tgax.geometry.residential import room_shell

# ITU radio material for the room shell. Same type/rationale as the S1 generator
# (assumption A6, docs/ASSUMPTIONS.md): [0980] S3 has no wall-penetration term,
# so one homogeneous interior material is the faithful RT abstraction.
_RADIO_MATERIAL_TYPE = "plasterboard"
_RADIO_MATERIAL_ID = "mat-room"

_SCENE_VERSION = "2.1.0"  # Mitsuba 3 scene format used by sionna.rt (box.xml pattern)

# NB: the hex-lattice helpers (_hex_cells/_cell_centres/_rings_for_cells, plus the
# unused _AXIAL_DIRS) moved to tgax.geometry.hexgrid in the Stage-8 S4 batch so S3
# and S4 share ONE lattice implementation (docs/DECISIONS.md D-stage8-3).


def _grid_from_cfg(cfg: dict, variant: str) -> tuple[int, int, float, float]:
    """Return (n_cells, reuse, room_margin_m, room_height_m) for the variant."""
    geo = cfg["geometry"]
    if variant == "full":
        reuse = int(geo["reuse"]["value"])
        n_cells = int(geo["reuse3_cells"]["value"] if reuse == 3
                      else geo["reuse1_cells"]["value"])
        margin = float(geo["room_margin_m"]["value"])
        height = float(geo["room_height_m"]["value"])
    elif variant == "mini":
        mini = geo["mini"]
        reuse = int(mini["reuse"]["value"])
        n_cells = int(geo["reuse3_cells"]["value"] if reuse == 3
                      else geo["reuse1_cells"]["value"])
        margin = float(mini["room_margin_m"]["value"])
        height = float(geo["room_height_m"]["value"])
    else:
        raise ValueError(f"variant must be 'full' or 'mini', got {variant!r}")
    if reuse not in (1, 3):
        raise ValueError(f"unsupported frequency reuse {reuse} (only 1 and 3 per [0980] S3)")
    return n_cells, reuse, margin, height


def _room_shell_mesh(lo: np.ndarray, hi: np.ndarray, thickness: float) -> trimesh.Trimesh:
    """Hollow room shell (shared implementation: tgax.geometry.residential.room_shell,
    same watertight construction as the S1 apartment shell)."""
    return room_shell(lo, hi, thickness)


def build(cfg: dict, out_dir, variant: str = "full") -> dict:
    """Generate the S3 scene. Returns the Stage-8 contract dict:

    n_cells, reuse, cell_centres [(x, y), ...], cell_radius_m,
    inter_bss_distance_m, room_box (lo, hi), meshes [ply paths],
    scene_xml (path to the Mitsuba XML), plus variant/wall_thickness_m/
    room_height_m/room_margin_m.
    """
    out = Path(out_dir)
    mesh_dir = out / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)

    n_cells, reuse, margin, height = _grid_from_cfg(cfg, variant)
    radius = float(cfg["geometry"]["bss_radius_m"]["value"])
    spacing = float(cfg["geometry"]["inter_bss_distance_m"]["value"])
    thickness = float(cfg["geometry"]["wall_thickness_m"]["value"])

    centres = cell_centres(rings_for_cells(n_cells), spacing)
    if centres.shape[0] != n_cells:
        raise RuntimeError(f"hex grid produced {centres.shape[0]} cells, expected {n_cells}")

    # Room shell: grid extent + radius + margin on every side (perimeter stays
    # `margin` beyond the outermost cell CENTRES + one cell radius).
    lo_xy = centres.min(axis=0) - radius - margin
    hi_xy = centres.max(axis=0) + radius + margin
    lo = np.array([lo_xy[0], lo_xy[1], 0.0], dtype=float)
    hi = np.array([hi_xy[0], hi_xy[1], height], dtype=float)

    shell = _room_shell_mesh(lo, hi, thickness)
    ply_path = mesh_dir / "room_shell.ply"
    shell.export(str(ply_path))

    scene_xml = out / "scene.xml"
    scene_xml.write_text(_scene_xml(thickness))

    return {
        "n_cells": n_cells,
        "reuse": reuse,
        "cell_centres": [(float(x), float(y)) for x, y in centres],
        "cell_radius_m": radius,
        "inter_bss_distance_m": spacing,
        "room_box": (lo, hi),
        "meshes": [str(ply_path)],
        "scene_xml": str(scene_xml),
        "variant": variant,
        "wall_thickness_m": thickness,
        "room_height_m": height,
        "room_margin_m": margin,
    }


def _scene_xml(thickness: float) -> str:
    """Mitsuba 3 XML (sionna.rt loadable). Structure mirrors the S1 generator
    (validated against installed mitsuba 3.9.1 / sionna 2.2.0 in tests/stage2)."""
    return f"""<scene version="{_SCENE_VERSION}">

\t<!-- Materials: room shell interior surfaces (ITU type from installed sionna
\t     list; same rationale as S1 assumption A6 - [0980] S3 has no wall term) -->
\t<bsdf type="itu-radio-material" id="{_RADIO_MATERIAL_ID}">
\t\t<string name="type" value="{_RADIO_MATERIAL_TYPE}"/>
\t\t<float name="thickness" value="{thickness}"/>
\t</bsdf>

\t<!-- Shapes: one hollow room shell spanning the hex-grid extent -->
\t<shape type="ply" id="room-shell">
\t\t<string name="filename" value="meshes/room_shell.ply"/>
\t\t<boolean name="face_normals" value="true"/>
\t\t<ref id="{_RADIO_MATERIAL_ID}" name="bsdf"/>
\t</shape>

</scene>
"""
