"""Render the ns-3 Munich crowd layout with Blender Cycles."""

import argparse
import json
import sys

import bpy
from pathlib import Path
from collections import defaultdict
import struct
import xml.etree.ElementTree as ET
from mathutils import Vector
from mathutils.bvhtree import BVHTree

def read_ply(path):
    header, data = path.read_bytes().split(b'end_header\n',1)
    if b'binary_little_endian' not in header:
        raise ValueError(f'Unsupported PLY {path}')
    n = faces = stride = 0
    reading_vertices = False
    for line in header.decode().splitlines():
        if line.startswith('element '):
            _, kind, count = line.split()
            reading_vertices = kind == 'vertex'
            if reading_vertices:
                n = int(count)
            elif kind == 'face':
                faces = int(count)
        elif reading_vertices and line.startswith('property float '):
            stride += 4
    vertices = [struct.unpack_from('<fff', data, i*stride) for i in range(n)]
    cursor = n*stride
    polygons = []
    for _ in range(faces):
        count = data[cursor]
        polygons.append(struct.unpack_from(f'<{count}i', data, cursor+1))
        cursor += 1+4*count
    return vertices, polygons

def collect(root):
    groups=defaultdict(lambda:([],[]))
    for shape in ET.parse(root/'munich.xml').findall('shape'):
        path=root/shape.find("string[@name='filename']").get('value')
        material=shape.find('ref').get('id') if shape.find('ref') is not None else 'ground'
        vs, fs=read_ply(path)
        v,f=groups['ground' if path.stem=='ground' else material]
        offset=len(v); v.extend(vs); f.extend(tuple(offset+i for i in face) for face in fs)
    return groups

def material(name, color, emission=0):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*color, 1)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get('Principled BSDF')
    shader.inputs['Base Color'].default_value = (*color, 1)
    shader.inputs['Roughness'].default_value = .85
    shader.inputs['Emission Color'].default_value = (*color, 1)
    shader.inputs['Emission Strength'].default_value = emission
    return mat


def mesh(name, vertices, faces, mat):
    data = bpy.data.meshes.new(name)
    data.from_pydata(vertices, [], faces)
    data.update()
    obj = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(obj)
    data.materials.append(mat)
    return obj


def cylinder(name, start, end, radius, mat):
    direction = end - start
    bpy.ops.mesh.primitive_cylinder_add(vertices=16, radius=radius, depth=direction.length,
                                        location=(start + end) / 2)
    obj = bpy.context.object
    obj.name = name
    obj.rotation_euler = direction.to_track_quat('Z', 'Y').to_euler()
    obj.data.materials.append(mat)


def label(name, pos, size, camera, mat):
    text = bpy.data.curves.new(name, 'FONT')
    text.body = name
    text.size = size
    text.align_x = 'CENTER'
    text.materials.append(mat)
    obj = bpy.data.objects.new(name, text)
    bpy.context.collection.objects.link(obj)
    obj.location = pos
    obj.rotation_euler = camera.rotation_euler
    return obj


def render(output, animate):
    root = Path(__file__).resolve().parents[1]
    models = root / 'model/ns3sionna/models'
    lines = (root / 'examples/munich-crowd-layout.txt').read_text().splitlines()
    ap = Vector(tuple(map(float, lines[0].split()[1:])))
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.delete(use_global=False)
    colors = {'ground': (.55,.60,.61), 'mat-itu_marble': (.71,.62,.48),
              'mat-itu_metal': (.32,.38,.43), 'mat-itu_brick': (.52,.26,.18),
              'mat-itu_wood': (.45,.33,.23), 'mat-itu_concrete': (.53,.57,.60)}
    city = collect(models / 'munich')
    trees = []
    for name, (vs, fs) in city.items():
        trees.append(BVHTree.FromPolygons(vs, fs))
        mesh(name, vs, fs, material(name, colors.get(name, colors['ground'])))

    def surface_height(x, y):
        hits = [tree.ray_cast(Vector((x,y,180)), Vector((0,0,-1))) for tree in trees]
        return max(hit.z for hit, *_ in hits if hit is not None)

    assert 0 < ap.z - surface_height(ap.x, ap.y) <= 2, 'AP must sit just above the roof'
    bpy.ops.object.camera_add(location=(89, 105, 118))
    camera = bpy.context.object
    target = Vector((29, 34, 11) if animate else (23, 30, 12))
    camera.rotation_euler = (target - camera.location).to_track_quat('-Z', 'Y').to_euler()
    camera.data.type = 'ORTHO'
    camera.data.ortho_scale = 87
    scene = bpy.context.scene
    scene.camera = camera

    sta = material('STA pedestrians', (.015,.49,.8), .12)
    passive = material('Passive pedestrians', (.98,.28,.045), .10)
    ap_mat = material('Rooftop AP', (.05,.8,.25), .2)
    station_label = material('STA marker text', (.55,.94,1), .65)
    labels = material('AP marker text', (.15,1,.20), 1.1)

    roof = Vector((ap.x, ap.y, surface_height(ap.x, ap.y)))
    cylinder('AP mast', roof, ap, .28, ap_mat)
    bpy.ops.mesh.primitive_uv_sphere_add(radius=.64, location=ap)
    bpy.context.object.name = 'AP radio'
    bpy.context.object.data.materials.append(ap_mat)
    label('AP', ap + Vector((0,0,2.1)), 1.65, camera, labels)

    animation = models / 'simple_room/meshes/human_walk'
    manifest = json.loads((animation / 'human_walk_animation.json').read_text())
    reference, faces = read_ply(animation / 'frames/frame_0001.ply')
    rotated_reference = [(-y, x, z) for x,y,z in reference]
    center = tuple((min(axis) + max(axis)) / 2 for axis in zip(*rotated_reference))
    frame_count = manifest['frames']
    stride = manifest['stride_per_loop_m']
    poses = [read_ply(animation / f'frames/frame_{i:04d}.ply')[0]
             for i in range(1, frame_count + 1)]

    walkers = []
    station = 0
    for line in lines[1:]:
        kind, *params = line.split()
        speed, x0, y0, x1, y1 = map(float, params)
        origin, end = Vector((x0, y0, 0)), Vector((x1, y1, 0))
        length = (end - origin).length
        for step in range(51):
            sample = origin.lerp(end, step / 50)
            assert abs(surface_height(sample.x, sample.y)) < .1, f'Blocked route: {line}'
        is_sta = kind == 'sta'
        obj = mesh(kind, reference, faces, sta if is_sta else passive)
        marker = None
        if is_sta:
            station += 1
            marker = label(f'STA {station}', origin, 1.15, camera, station_label)
        walkers.append((obj, marker, speed, origin, end, length))
    assert station == 5 and len(walkers) == 15

    def place_walkers(time):
        for obj, marker, speed, origin, end, length in walkers:
            travel = time * speed
            progress = travel % (2 * length)
            heading = (end - origin).normalized()
            if progress >= length:
                progress = 2 * length - progress
                heading.negate()
            position = origin.lerp(end, progress / length)
            phase = travel / stride * frame_count % frame_count
            first = int(phase)
            weight = phase - first
            coords = []
            for v1, v2 in zip(poses[first], poses[(first + 1) % frame_count]):
                x, y, z = ((1 - weight)*a + weight*b for a, b in zip(v1, v2))
                u, v = -y - center[0], x - center[1]
                coords.extend((position.x + heading.x*u - heading.y*v,
                               position.y + heading.y*u + heading.x*v,
                               .8561 + z - center[2]))
            obj.data.vertices.foreach_set('co', coords)
            obj.data.update()
            if marker is not None:
                marker.location = position + Vector((0, 0, 2.0))

    bpy.ops.object.light_add(type='SUN', rotation=(.56,-.52,-.72))
    bpy.context.object.data.energy = 2.4
    bpy.context.object.data.angle = .12
    scene.world.color = (.36,.41,.49)
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = 20
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1600
    scene.render.resolution_y = 1080
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = 'PNG'
    if animate:
        fps = 12
        output.mkdir(parents=True, exist_ok=True)
        scene.cycles.samples = 4
        scene.render.resolution_percentage = 60
        for frame in range(6 * fps):
            place_walkers(frame / fps)
            scene.render.filepath = str(output / f'frame-{frame:04d}.png')
            bpy.ops.render.render(write_still=True)
    else:
        place_walkers(5)
        scene.render.filepath = str(output)
        bpy.ops.render.render(write_still=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path, help='PNG file or animation frame directory')
    parser.add_argument('--animate', action='store_true', help='Render six seconds at 12 FPS')
    args = parser.parse_args(sys.argv[sys.argv.index('--') + 1:])
    render(args.output.resolve(), args.animate)
