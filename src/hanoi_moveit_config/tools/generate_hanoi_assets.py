#!/usr/bin/env python3
"""Regenerate the measured, static Hanoi world and metre-based ring meshes."""
import argparse
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET


def ring_triangles(outer, inner, height, segments=96):
    """Closed annulus: outer wall, inner wall, top and bottom, facing outward."""
    triangles = []
    for index in range(segments):
        a, b = (2 * math.pi * i / segments for i in (index, (index + 1) % segments))
        def point(radius, angle, z):
            return (radius * math.cos(angle), radius * math.sin(angle), z)
        ob, on = point(outer, a, -height / 2), point(outer, b, -height / 2)
        ot, om = point(outer, a, height / 2), point(outer, b, height / 2)
        ib, inn = point(inner, a, -height / 2), point(inner, b, -height / 2)
        it, im = point(inner, a, height / 2), point(inner, b, height / 2)
        for quad in ((ob, on, om, ot), (ib, it, im, inn),
                     (ot, om, im, it), (ob, ib, inn, on)):
            triangles.extend(((quad[0], quad[1], quad[2]),
                              (quad[0], quad[2], quad[3])))
    return triangles


def write_stl(path, triangles):
    with path.open('wb') as stream:
        stream.write(b'Hanoi annulus; coordinates in metres'.ljust(80, b'\0'))
        stream.write(struct.pack('<I', len(triangles)))
        for triangle in triangles:
            a, b, c = triangle
            u = [b[i] - a[i] for i in range(3)]
            v = [c[i] - a[i] for i in range(3)]
           
           
            normal = [u[1]*v[2]-u[2]*v[1], u[2]*v[0]-u[0]*v[2],
                      u[0]*v[1]-u[1]*v[0]]
            length = math.sqrt(sum(x*x for x in normal))
            normal = [x / length for x in normal]
            stream.write(struct.pack('<12fH', *normal, *a, *b, *c, 0))


def add_model(world, name, xyz, shape, dimensions, color):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(str(v) for v in (*xyz, 0, 0, 0))
    link = ET.SubElement(model, 'link', name='body')
    for kind in ('collision', 'visual'):
        element = ET.SubElement(link, kind, name=name + '_' + kind)
        geometry = ET.SubElement(element, 'geometry')
        primitive = ET.SubElement(geometry, shape)
        if shape == 'box':
            ET.SubElement(primitive, 'size').text = ' '.join(map(str, dimensions))
        elif shape == 'cylinder':
            ET.SubElement(primitive, 'radius').text = str(dimensions[0])
            ET.SubElement(primitive, 'length').text = str(dimensions[1])
        else:
            ET.SubElement(primitive, 'uri').text = (
                'package://hanoi_moveit_config/config/meshes/' + dimensions)
        if kind == 'visual':
            material = ET.SubElement(element, 'material')
            for field in ('ambient', 'diffuse'):
                ET.SubElement(material, field).text = color


def generate(output):
    output.mkdir(parents=True, exist_ok=True)
    (output / 'meshes').mkdir(exist_ok=True)
    sdf = ET.Element('sdf', version='1.9')
    world = ET.SubElement(sdf, 'world', name='hanoi')
    physics = ET.SubElement(world, 'physics', name='1ms', type='ignored')
    ET.SubElement(physics, 'max_step_size').text = '0.001'
    ET.SubElement(physics, 'real_time_factor').text = '1.0'
    for filename, name in (('physics', 'Physics'), ('user-commands', 'UserCommands'),
                           ('scene-broadcaster', 'SceneBroadcaster'), ('contact', 'Contact')):
        ET.SubElement(world, 'plugin', filename=f'gz-sim-{filename}-system',
                      name=f'gz::sim::systems::{name}')
    light = ET.SubElement(world, 'light', name='sun', type='directional')
    ET.SubElement(light, 'pose').text = '0 0 10 0 0 0'
    ET.SubElement(light, 'direction').text = '-0.5 0.1 -0.9'
    ET.SubElement(light, 'diffuse').text = '0.8 0.8 0.8 1'
    ET.SubElement(light, 'cast_shadows').text = 'true'
    # Z=0 is the common surface; the supporting slab thickness/extent is illustrative.
    add_model(world, 'supporting_surface', (0, 0, -0.025), 'box', (2, 2, 0.05), '0.7 0.7 0.7 1')
    add_model(world, 'robot_platform', (0, 0, 0.0085), 'box', (0.195, 0.195, 0.017), '0.25 0.25 0.28 1')
    add_model(world, 'hanoi_table', (0.23, 0, 0.05), 'box', (0.20, 0.30, 0.10), '0.55 0.35 0.18 1')
    # Left is +Y when looking from the robot along +X.
    for name, y in (('left', 0.10), ('middle', 0.0), ('right', -0.10)):
        add_model(world, 'peg_' + name, (0.19, y, 0.14), 'cylinder', (0.0065, 0.08), '0.8 0.65 0.4 1')
    for name, outer, inner, z, color in (
        ('large', 0.05, 0.04, 0.11, '0.2 0.35 0.9 1'),
        ('medium', 0.0425, 0.0325, 0.13, '0.2 0.8 0.3 1'),
        ('small', 0.035, 0.025, 0.15, '0.9 0.2 0.2 1'),
    ):
        filename = 'ring_' + name + '.stl'
        write_stl(output / 'meshes' / filename, ring_triangles(outer, inner, 0.02))
        add_model(world, 'ring_' + name, (0.19, 0.10, z), 'mesh', filename, color)
    ET.indent(sdf, space='  ')
    ET.ElementTree(sdf).write(output / 'hanoi_world.sdf', encoding='utf-8', xml_declaration=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-directory', type=Path, required=True)
    generate(parser.parse_args().output_directory)
