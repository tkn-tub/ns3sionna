"""S1 residential building generator (Stage 2).

Deterministic scene generation from config/tgax/s1_residential.yaml:
  - apartment grid per floor (cfg geometry.apartments_grid, [rows, cols] convention:
    rows along +y, cols along +x — axis assignment is a free convention, the grid
    values themselves are from [0980] '1 - Residential Scenario')
  - each apartment is a hollow room shell (outer box minus inverted inner cavity
    box) so walls/floor/ceiling have physical thickness (cfg
    geometry.wall_thickness_m) — closed, watertight, outward-oriented, positive net
    volume (verified with trimesh in tests/stage2)
  - one Mitsuba XML scene referencing the written .ply files (format validated
    against the installed mitsuba 3.9.1 / sionna 2.2.0: same structure as
    sionna/rt/scenes/box/box.xml, material type from the installed
    ITU_MATERIALS_PROPERTIES list)

Variants: "full" = the S1 scenario from config; "mini" = 1-floor smoke scene
(cfg geometry.mini, assumption A5 — development variant, not an IEEE parameter).

No randomness here (rule 8 applies to tgax.nodes.drop).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import trimesh

# ITU radio material for apartment interior surfaces. The *type string* is from the
# installed sionna.rt radio_materials list (verified 2026-12-18: 'plasterboard' is a
# valid ITU type); the final material assignment/calibration is Stage 3's job.
_RADIO_MATERIAL_TYPE = "plasterboard"
_RADIO_MATERIAL_ID = "mat-apartment"

_SCENE_VERSION = "2.1.0"  # Mitsuba 3 scene format used by sionna.rt (box.xml pattern)


def _grid_from_cfg(cfg: dict, variant: str) -> tuple[int, list[int]]:
    """Return (n_floors, [rows, cols]) for the requested variant."""
    if variant == "full":
        n_floors = int(cfg["geometry"]["floors"]["value"])
        grid = [int(v) for v in cfg["geometry"]["apartments_grid"]["value"]]
    elif variant == "mini":
        mini = cfg["geometry"]["mini"]
        n_floors = int(mini["floors"]["value"])
        grid = [int(v) for v in mini["apartments_grid"]["value"]]
    else:
        raise ValueError(f"variant must be 'full' or 'mini', got {variant!r}")
    if len(grid) != 2 or min(grid) < 1 or n_floors < 1:
        raise ValueError(f"invalid grid/floors for variant {variant!r}: {grid}, {n_floors}")
    return n_floors, grid


def room_shell(lo: np.ndarray, hi: np.ndarray, thickness: float) -> trimesh.Trimesh:
    """Hollow room shell inside [lo, hi]: outer box minus inverted inner cavity.

    The inner box has flipped normals so its divergence-theorem contribution is
    negative -> net volume = outer - cavity > 0, and every edge still borders
    exactly two faces (watertight). Public since Stage 8 (S2 enterprise reuses
    it per office); the S1 generator and tgax.geometry.enterprise use it too.
    """
    ext = hi - lo
    if not np.all(ext > 2 * thickness):
        raise ValueError(f"apartment extent {ext} too small for wall thickness {thickness}")
    center = (lo + hi) / 2.0
    outer = trimesh.creation.box(extents=ext)
    outer.apply_translation(center)
    inner = trimesh.creation.box(extents=ext - 2 * thickness)
    inner.apply_translation(center)
    inner.invert()  # flip normals so the cavity subtracts from the volume
    shell = trimesh.util.concatenate([outer, inner])
    if not shell.is_watertight or shell.volume <= 0:
        raise RuntimeError("room shell failed watertight/positive-volume check (bug)")
    return shell


def build(cfg: dict, out_dir, variant: str = "full") -> dict:
    """Generate the S1 scene. Returns the Stage-2 contract dict:

    n_floors, n_apartments, apartment_boxes [(lo, hi), ...], meshes [ply paths],
    scene_xml (path to the Mitsuba XML), plus variant/apartment_size_m/wall_thickness_m.
    """
    out = Path(out_dir)
    mesh_dir = out / "meshes"
    mesh_dir.mkdir(parents=True, exist_ok=True)

    n_floors, (rows, cols) = _grid_from_cfg(cfg, variant)
    size = [float(v) for v in cfg["geometry"]["apartment_size_m"]["value"]]  # x, y, z
    thickness = float(cfg["geometry"]["wall_thickness_m"]["value"])

    apartment_boxes: list[tuple] = []
    mesh_paths: list[str] = []
    apt_index = 0
    for f in range(n_floors):
        for r in range(rows):
            for c in range(cols):
                lo = np.array([c * size[0], r * size[1], f * size[2]], dtype=float)
                hi = lo + np.array(size, dtype=float)
                apartment_boxes.append((lo, hi))
                name = f"apartment_{apt_index:04d}"
                shell = room_shell(lo, hi, thickness)
                ply_path = mesh_dir / f"{name}.ply"
                shell.export(str(ply_path))
                mesh_paths.append(str(ply_path))
                apt_index += 1

    scene_xml = out / "scene.xml"
    scene_xml.write_text(_scene_xml(len(mesh_paths), thickness))

    return {
        "n_floors": n_floors,
        "n_apartments": len(apartment_boxes),
        "apartment_boxes": apartment_boxes,
        "meshes": mesh_paths,
        "scene_xml": str(scene_xml),
        "variant": variant,
        "apartment_size_m": size,
        "wall_thickness_m": thickness,
    }


def _scene_xml(n_shapes: int, thickness: float) -> str:
    """Mitsuba 3 XML (sionna.rt loadable). Structure mirrors sionna/rt/scenes/box/
    box.xml (verified against installed mitsuba 3.9.1 / sionna 2.2.0). Shape entries
    are added by the caller via scene geometry; here we emit one shared radio
    material and the shapes reference relative .ply paths (resolved against this
    file's directory by mitsuba). Delegates to :func:`scene_xml_for_shells`
    (public since Stage 8)."""
    mesh_files = [f"meshes/apartment_{i:04d}.ply" for i in range(n_shapes)]
    return scene_xml_for_shells(mesh_files, thickness, id_prefix="apt",
                                material_comment="apartment interior surfaces")


def scene_xml_for_shells(mesh_files: list[str], thickness: float,
                         id_prefix: str = "apt",
                         material_comment: str = "room interior surfaces") -> str:
    """Mitsuba 3 XML (sionna.rt loadable) for a list of room-shell .ply files.

    Structure mirrors sionna/rt/scenes/box/box.xml (verified against installed
    mitsuba 3.9.1 / sionna 2.2.0): one shared itu-radio-material, one ply shape
    per entry; `mesh_files` are paths relative to the scene XML's directory.
    Public since Stage 8 (tgax.geometry.enterprise emits one shell per office).
    """
    shapes = "\n".join(
        f'\t<shape type="ply" id="{id_prefix}-{i:04d}">\n'
        f'\t\t<string name="filename" value="{rel}"/>\n'
        f'\t\t<boolean name="face_normals" value="true"/>\n'
        f'\t\t<ref id="{_RADIO_MATERIAL_ID}" name="bsdf"/>\n'
        f"\t</shape>"
        for i, rel in enumerate(mesh_files)
    )
    return f"""<scene version="{_SCENE_VERSION}">

\t<!-- Materials: {material_comment} (ITU type from installed sionna list;
\t     final material calibration is Stage 3) -->
\t<bsdf type="itu-radio-material" id="{_RADIO_MATERIAL_ID}">
\t\t<string name="type" value="{_RADIO_MATERIAL_TYPE}"/>
\t\t<float name="thickness" value="{thickness}"/>
\t</bsdf>

\t<!-- Shapes: one hollow room shell per mesh file -->
{shapes}

</scene>
"""