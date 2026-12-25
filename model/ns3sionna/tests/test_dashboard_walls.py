"""Tests for dashboard.walls (top-view scene geometry extraction).

The happy path needs trimesh (an existing project-env dependency). Where
trimesh is absent (local mirror), the fail-soft contract is asserted instead —
both branches are real behaviour; ai1 exercises the happy path.
"""
import os

import pytest

from dashboard import walls as walls_mod
from dashboard.walls import WallCache, extract_walls, parse_ply_files

BOX_PLY = """ply
format ascii 1.0
element vertex 8
property float x
property float y
property float z
element face 6
property list uchar int vertex_indices
end_header
0 0 0
2 0 0
2 1 0
0 1 0
0 0 3
2 0 3
2 1 3
0 1 3
4 0 1 2 3
4 4 5 6 7
4 0 1 5 4
4 1 2 6 5
4 2 3 7 6
4 3 0 4 7
"""

SCENE_XML = """<?xml version="1.0" encoding="utf-8"?>
<scene version="2.1.0">
  <shape type="ply" id="mesh-Box" name="mesh-Box">
    <string name="filename" value="meshes/Box.ply"/>
    <boolean name="face_normals" value="true"/>
  </shape>
  <shape type="ply" id="mesh-Missing" name="mesh-Missing">
    <string name="filename" value="meshes/Missing.ply"/>
  </shape>
  <shape type="cube" id="decor">
    <string name="id" value="decor"/>
  </shape>
</scene>
"""


def make_scene(tmp_path):
    (tmp_path / "meshes").mkdir()
    xml = tmp_path / "scene.xml"
    xml.write_text(SCENE_XML)
    (tmp_path / "meshes" / "Box.ply").write_text(BOX_PLY)
    return str(xml)


def trimesh_available():
    try:
        import trimesh  # noqa: F401
        return True
    except Exception:
        return False


class TestParsePlyFiles:
    def test_extracts_ply_shapes_only(self, tmp_path):
        xml = make_scene(tmp_path)
        files = parse_ply_files(xml)
        assert len(files) == 2  # Box.ply + Missing.ply (cube ignored)
        assert all(os.path.isabs(f) for f in files)
        assert any(f.endswith(os.path.join("meshes", "Box.ply")) for f in files)

    def test_missing_file_returns_empty(self, tmp_path):
        assert parse_ply_files(str(tmp_path / "nope.xml")) == []

    def test_malformed_xml_returns_empty(self, tmp_path):
        bad = tmp_path / "bad.xml"
        bad.write_text("<scene><shape")
        assert parse_ply_files(str(bad)) == []


class TestExtractWalls:
    def test_box_projects_to_rectangle(self, tmp_path):
        xml = make_scene(tmp_path)
        result = extract_walls(xml)
        if not trimesh_available():
            # fail-soft contract where trimesh is absent
            assert result["segments"] == []
            assert result["note"] is not None
            return
        # 2x1x3 box: vertical edges project to points (dropped); the 4
        # outline segments survive top/bottom dedup; quad triangulation adds
        # one interior diagonal -> 5 unique segments total.
        assert result["meshes"] == 1  # Missing.ply skipped, box loaded
        assert len(result["segments"]) == 5

        def norm(s):
            a = (round(s[0], 3), round(s[1], 3))
            b = (round(s[2], 3), round(s[3], 3))
            return tuple(sorted([a, b]))

        segset = {norm(s) for s in result["segments"]}
        outline = {norm([0, 0, 2, 0]), norm([2, 0, 2, 1]),
                   norm([2, 1, 0, 1]), norm([0, 1, 0, 0])}
        assert outline.issubset(segset)
        bbox = result["bbox"]
        assert bbox == pytest.approx([0.0, 0.0, 2.0, 1.0], abs=0.011)

    def test_missing_xml_is_soft(self, tmp_path):
        result = extract_walls(str(tmp_path / "nope.xml"))
        assert result["segments"] == []
        assert result["note"] is not None

    def test_never_raises_on_garbage(self, tmp_path):
        junk = tmp_path / "junk.xml"
        junk.write_bytes(b"\x00\x01\x02 not xml at all")
        result = extract_walls(str(junk))
        assert result["segments"] == []


def box_ply(dx=0.0, dy=0.0, ex=2.0, ey=1.0, ez=3.0):
    """ASCII PLY of an axis-aligned box translated by (dx, dy)."""
    v = [
        (dx, dy, 0), (dx + ex, dy, 0), (dx + ex, dy + ey, 0), (dx, dy + ey, 0),
        (dx, dy, ez), (dx + ex, dy, ez), (dx + ex, dy + ey, ez), (dx, dy + ey, ez),
    ]
    faces = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4),
             (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    lines = ["ply", "format ascii 1.0", f"element vertex {len(v)}",
             "property float x", "property float y", "property float z",
             f"element face {len(faces)}", "property list uchar int vertex_indices",
             "end_header"]
    lines += [f"{x} {y} {z}" for (x, y, z) in v]
    lines += [f"{len(f)} " + " ".join(str(i) for i in f) for f in faces]
    return "\n".join(lines) + "\n"


def ground_ply(span=1000.0):
    """ASCII PLY of a flat horizontal quad (the scene floor), centred at origin."""
    h = span / 2.0
    v = [(-h, -h, 0), (h, -h, 0), (h, h, 0), (-h, h, 0)]
    faces = [(0, 1, 2), (0, 2, 3)]
    lines = ["ply", "format ascii 1.0", f"element vertex {len(v)}",
             "property float x", "property float y", "property float z",
             f"element face {len(faces)}", "property list uchar int vertex_indices",
             "end_header"]
    lines += [f"{x} {y} {z}" for (x, y, z) in v]
    lines += [f"{len(f)} " + " ".join(str(i) for i in f) for f in faces]
    return "\n".join(lines) + "\n"


def scene_xml_with(meshes):
    """Scene XML referencing {name: ply_content} under meshes/."""
    shapes = []
    for name in meshes:
        shapes.append(
            f'  <shape type="ply" id="{name}" name="{name}">\n'
            f'    <string name="filename" value="meshes/{name}.ply"/>\n'
            f"  </shape>")
    return ('<?xml version="1.0" encoding="utf-8"?>\n<scene version="2.1.0">\n'
            + "\n".join(shapes) + "\n</scene>\n")


def make_scene_multi(tmp_path, meshes):
    (tmp_path / "meshes").mkdir(exist_ok=True)
    for name, content in meshes.items():
        (tmp_path / "meshes" / f"{name}.ply").write_text(content)
    xml = tmp_path / "scene.xml"
    xml.write_text(scene_xml_with(meshes))
    return str(xml)


class TestGroundExclusion:
    """A flat, huge mesh is the scene floor, not a wall: it must be dropped."""

    def test_flat_huge_ground_is_excluded(self, tmp_path):
        if not trimesh_available():
            pytest.skip("trimesh not available")
        xml = make_scene_multi(tmp_path, {
            "ground": ground_ply(span=1000.0),   # flat 1000x1000 quad -> floor
            "box": box_ply(dx=0.0, dy=0.0),      # small 2x1x3 building
        })
        result = extract_walls(xml)
        # the ground mesh is skipped before counting -> only the box loaded
        assert result["meshes"] == 1
        assert result["note"] is not None and "ground" in result["note"]
        # only the box's 5 segments survive; bbox reflects the box, not the floor
        assert len(result["segments"]) == 5
        assert result["bbox"] == pytest.approx([0.0, 0.0, 2.0, 1.0], abs=0.011)

    def test_small_flat_mesh_is_kept(self, tmp_path):
        """Flatness alone must not drop a mesh: a small flat slab is geometry."""
        if not trimesh_available():
            pytest.skip("trimesh not available")
        # flat (ez=0) but only 4 m across -> below GROUND_MIN_SPAN_M -> kept
        xml = make_scene_multi(tmp_path, {"slab": box_ply(ex=4.0, ey=4.0, ez=0.0)})
        result = extract_walls(xml)
        assert result["meshes"] == 1
        assert result["note"] is None
        assert len(result["segments"]) > 0

    def test_large_but_tall_mesh_is_kept(self, tmp_path):
        """A tall building (large z-extent) is never treated as ground."""
        if not trimesh_available():
            pytest.skip("trimesh not available")
        # 600 m footprint but 100 m tall -> not flat -> kept despite size
        xml = make_scene_multi(tmp_path, {"tower": box_ply(ex=600.0, ey=600.0, ez=100.0)})
        result = extract_walls(xml)
        assert result["meshes"] == 1
        assert result["note"] is None


class TestSegmentCapDecimation:
    """The cap must decimate uniformly, not drop one spatial region."""

    def test_cap_keeps_spatial_extent(self, tmp_path, monkeypatch):
        if not trimesh_available():
            pytest.skip("trimesh not available")
        # 6 boxes spread along x (0..50 m). Each yields 5 segments -> 30 total.
        meshes = {f"b{i}": box_ply(dx=float(i * 10)) for i in range(6)}
        xml = make_scene_multi(tmp_path, meshes)
        monkeypatch.setattr(walls_mod, "MAX_SEGMENTS", 10)
        result = extract_walls(xml)
        assert result["note"] is not None and "cap" in result["note"]
        assert len(result["segments"]) <= 10
        # uniform stride keeps the sorted-order extremes -> full x extent survives.
        # (the old lexicographic cut would keep only the low-x boxes, x<=~12)
        xs = [c for s in result["segments"] for c in (s[0], s[2])]
        assert max(xs) > 40.0, f"high-x region dropped: xmax={max(xs)}"

    def test_no_cap_when_under_budget(self, tmp_path, monkeypatch):
        if not trimesh_available():
            pytest.skip("trimesh not available")
        xml = make_scene_multi(tmp_path, {"box": box_ply()})
        monkeypatch.setattr(walls_mod, "MAX_SEGMENTS", 1000)
        result = extract_walls(xml)
        assert result["note"] is None
        assert len(result["segments"]) == 5


class TestWallCache:
    def test_missing_file_note(self, tmp_path):
        cache = WallCache()
        result = cache.get(str(tmp_path / "nope.xml"))
        assert "not found" in result["note"]

    def test_cache_hit_returns_same_object(self, tmp_path):
        xml = make_scene(tmp_path)
        cache = WallCache()
        first = cache.get(xml)
        second = cache.get(xml)
        assert first is second  # cached, not re-extracted