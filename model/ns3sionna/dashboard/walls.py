"""Static top-view wall/outline geometry for the dashboard node map.

Derives the wall layout from the Mitsuba scene XML that the running server
loaded: every <shape type="ply"> mesh is projected onto the x-y plane and its
edges are collected (deduplicated on a 1 cm grid). This is a floor-plan
silhouette of the actual rendered geometry — no invented wall rectangles.

Best-effort contract: any failure (missing trimesh, unreadable mesh, malformed
XML) yields an empty segment list plus a `note`, never an exception, so the
map still shows node trails without walls.
"""
from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from typing import Optional

# Dedup grid for projected edges (1 cm). Removes tessellation noise without
# visibly altering 0.1 m walls on the map.
GRID_M = 0.01
# Payload safety bound. NOT a physical constant (assumption: browser/payload
# budget). The Munich outdoor scene yields ~35.4k unique projected edges, so
# the bound is set above that to keep the full city silhouette; it only engages
# for pathological scenes. When it does engage, segments are decimated with a
# uniform stride over the sorted order so the whole scene stays represented —
# the previous lexicographic cut dropped one spatial region entirely (half the
# map vanished).
MAX_SEGMENTS = 60000
# A mesh is treated as a ground/backdrop plane (not a wall) when it is BOTH
# flat AND far larger than any real structure. Munich ground.ply is a 4-vertex
# quad spanning 1475 x 1206 m with z-extent 0; the largest building is 270 m.
# The thresholds sit in the gap between the two (assumption: scene geometry —
# flatness alone is not enough, since small flat roof/metal elements exist).
GROUND_FLAT_M = 0.5        # z-extent below this  => horizontal plane
GROUND_MIN_SPAN_M = 500.0  # x/y span above this  => backdrop, not a building


def parse_ply_files(scene_xml_path: str) -> list:
    """PLY filenames referenced by <shape type="ply"> in the scene XML.

    Returns absolute, normalized paths; [] on any parse problem.
    """
    try:
        root = ET.parse(scene_xml_path).getroot()
    except Exception:
        return []
    base = os.path.dirname(os.path.abspath(scene_xml_path))
    files = []
    for shape in root.findall(".//shape"):
        if shape.get("type") != "ply":
            continue
        for s in shape.findall("string"):
            if s.get("name") == "filename" and s.get("value"):
                files.append(os.path.normpath(os.path.join(base, s.get("value"))))
    return files


def extract_walls(scene_xml_path: str) -> dict:
    """Top-view wall segments of a scene XML.

    Return: {"segments": [[x0, y0, x1, y1], ...], "bbox": [xmin, ymin, xmax, ymax] | None,
             "meshes": int, "note": str | None}
    Coordinates are meters (scene units). Never raises.
    """
    result = {"segments": [], "bbox": None, "meshes": 0, "note": None}
    try:
        import trimesh  # optional; an env dependency of the RT stack

        ply_files = parse_ply_files(scene_xml_path)
        if not ply_files:
            result["note"] = "no ply shapes found in scene xml"
            return result

        segs = set()
        loaded = 0
        skipped_ground = 0
        for path in ply_files:
            try:
                mesh = trimesh.load(path, force="mesh")
                verts = mesh.vertices
                if verts is None or len(verts) == 0:
                    continue
                # Skip ground/backdrop planes: a flat mesh spanning far beyond
                # any real structure is the scene floor, not a wall. Including
                # it would draw a huge rectangle + diagonal across the map and
                # stretch the view bounds to the floor extent (city squeezed
                # into one corner). See GROUND_* constants above.
                ex = float(verts[:, 0].max() - verts[:, 0].min())
                ey = float(verts[:, 1].max() - verts[:, 1].min())
                ez = float(verts[:, 2].max() - verts[:, 2].min())
                if ez < GROUND_FLAT_M and max(ex, ey) > GROUND_MIN_SPAN_M:
                    skipped_ground += 1
                    continue
                for a, b in mesh.edges_unique:
                    pa = verts[a]
                    pb = verts[b]
                    qa = (int(round(float(pa[0]) / GRID_M)), int(round(float(pa[1]) / GRID_M)))
                    qb = (int(round(float(pb[0]) / GRID_M)), int(round(float(pb[1]) / GRID_M)))
                    if qa == qb:
                        continue  # degenerate in top view
                    segs.add((min(qa, qb), max(qa, qb)))
                loaded += 1
            except Exception:
                continue  # one bad mesh must not kill the others

        if loaded == 0:
            result["note"] = "no ply mesh could be loaded"
            return result

        if len(segs) > MAX_SEGMENTS:
            # Uniform stride over the sorted order: keeps the spatial extent and
            # represents the whole scene, instead of the old lexicographic cut
            # that dropped one region entirely.
            ordered = sorted(segs)
            n = len(ordered)
            idx = sorted({round(i * (n - 1) / (MAX_SEGMENTS - 1)) for i in range(MAX_SEGMENTS)})
            segs = {ordered[i] for i in idx}
            result["note"] = f"segment cap {MAX_SEGMENTS} reached (uniform decimation)"

        if skipped_ground:
            note = f"excluded {skipped_ground} ground/backdrop mesh(es)"
            result["note"] = f"{result['note']}; {note}" if result["note"] else note

        for (qa, qb) in sorted(segs):
            result["segments"].append([qa[0] * GRID_M, qa[1] * GRID_M,
                                       qb[0] * GRID_M, qb[1] * GRID_M])
        xs = [s[0] for s in result["segments"]] + [s[2] for s in result["segments"]]
        ys = [s[1] for s in result["segments"]] + [s[3] for s in result["segments"]]
        if xs:
            result["bbox"] = [min(xs), min(ys), max(xs), max(ys)]
        result["meshes"] = loaded
        return result
    except Exception as exc:
        result["note"] = f"wall extraction failed: {exc}"
        return result


class WallCache:
    """Caches extract_walls() per (path, mtime); walls are static per scene."""

    def __init__(self):
        self._cache = {}

    def get(self, scene_xml_path: str) -> dict:
        try:
            mtime = os.path.getmtime(scene_xml_path)
        except OSError:
            return {"segments": [], "bbox": None, "meshes": 0,
                    "note": f"scene xml not found: {scene_xml_path}"}
        key = (os.path.abspath(scene_xml_path), mtime)
        if key not in self._cache:
            self._cache[key] = extract_walls(scene_xml_path)
        return self._cache[key]