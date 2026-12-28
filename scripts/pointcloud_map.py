#!/usr/bin/env python3
"""The simulated campus as point cloud map, for the localization of Autoware.

Puts points on everything in the world of campus_gyor_gz that stands still and that a lidar can see, so that the map
fits what the simulated lidars measure (the scan of the real campus shows more than the low-poly models have).

  ros2 run campus_gyor_gz_autoware pointcloud_map.py OUT.pcd [--spacing 0.4] [--reach 80] [--lanelet MAP.osm]
"""
import argparse
import math
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory

CARS = 'leaf', 'lexus'
DEEP = 2.0      # [m] a lidar sees into the leaves, on average


def triangles(path, part=None):
    """(n, 3, 3) of an OBJ file or of one of its objects."""
    vertices, faces, now = [], [], None
    with open(path) as fh:
        for line in fh:
            if line.startswith('v '):
                vertices.append(line.split()[1:4])
            elif line.startswith('o '):
                now = line.split()[1]
            elif line.startswith('f ') and part in (None, now):
                corner = [int(c.split('/')[0]) - 1 for c in line.split()[1:]]
                faces += [(corner[0], a, b) for a, b in zip(corner[1:], corner[2:])]
    return np.array(vertices, float)[np.array(faces)]


def cylinder(radius, length, sides=8):
    a = np.linspace(0, 2 * math.pi, sides + 1)
    low, high = (np.c_[radius * np.cos(a), radius * np.sin(a), np.full(sides + 1, z)] for z in (-length / 2, length / 2))
    return np.r_[np.stack([low[:-1], low[1:], high[1:]], 1), np.stack([low[:-1], high[1:], high[:-1]], 1)]


def visible(world, models):
    """(triangles, whether they are leaves) of the visuals of all models the world includes, but for the cars and for
    water, of which a lidar sees next to nothing. All of them stand in the map frame."""
    names = re.findall(r'<uri>model://(\w+)</uri>', open(world).read())
    for name in (n for n in names if n not in CARS):
        with open(os.path.join(models, name, 'model.sdf')) as fh:
            model = ET.fromstring(re.sub('<!--.*?-->', '', fh.read(), flags=re.S))
        for link in model.iter('link'):
            place = [float(v) for v in link.findtext('pose', '0 0 0').split()[:3]]
            for visual in link.iterfind('visual'):
                shape, light = visual.find('geometry/*'), float(visual.findtext('laser_retro', '25'))
                if light > 1 and shape.tag == 'mesh':
                    path = shape.findtext('uri').strip().replace('model://', models + '/')
                    yield triangles(path, shape.findtext('submesh/name')) + place, 1000 <= light < 1999
                elif light > 1 and shape.tag == 'cylinder':
                    yield cylinder(float(shape.findtext('radius')), float(shape.findtext('length'))) + place, False


def lanelet_points(path):
    """x, y of the map points of a lanelet2 file with local coordinates."""
    text = open(path).read()
    return np.array([[float(v) for v in re.findall(rf"k=[\"']local_{axis}[\"'] v=[\"']([-\d.]+)", text)] for axis in 'xy']).T


def near(points, places, reach):
    """Which points are nearer than reach to one of the places (on a grid of 5 m)."""
    low = places.min(0) - reach - 5
    cells = np.zeros(((places.max(0) + reach + 10 - low) / 5).astype(int), bool)
    n = int(reach // 5)
    disc = np.array([(i, j) for i in range(-n, n + 1) for j in range(-n, n + 1) if i * i + j * j <= n * n])
    i, j = (np.unique(((places - low) / 5).astype(int), axis=0)[:, None] + disc).reshape(-1, 2).T
    cells[i, j] = True
    at = ((points[:, :2] - low) / 5).astype(int)
    inside = ((at >= 0) & (at < cells.shape)).all(1)
    inside[inside] = cells[tuple(at[inside].T)]
    return inside


def spread(t, leaves, spacing, rng):
    """Points on triangles, about one in every cube of the size spacing; of leaves in the depth the lidars see (sensor_bridge.cpp)."""
    a, u, v = t[:, 0], t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
    area = np.linalg.norm(np.cross(u, v), axis=1) / 2
    i = np.repeat(np.arange(len(t)), rng.poisson(2.5 * area / spacing ** 2))
    p, q = rng.random((2, len(i)))
    p, q = np.where(p + q > 1, 1 - p, p), np.where(p + q > 1, 1 - q, q)
    points = a[i] + p[:, None] * u[i] + q[:, None] * v[i]
    if leaves:
        out = np.cross(u, v) / (2 * area[:, None])
        points -= out[i] * np.minimum(rng.exponential(DEEP, len(i)), 1.4 * DEEP)[:, None]
    return points


def pointcloud(world, models, lanelet=None, spacing=0.4, reach=80.0):
    rng, places, points = np.random.default_rng(0), lanelet_points(lanelet) if lanelet else None, []
    for t, leaves in reversed(list(visible(world, models))):      # the ground last: where a road lies on it only the road counts
        p = spread(t, leaves, spacing, rng)
        points.append(p[near(p, places, reach)] if lanelet else p)
    points = np.concatenate(points)
    cell = np.floor((points - points.min(0)) / spacing).astype(np.int64)
    n = cell.max(0) + 1
    first = np.unique((cell[:, 0] * n[1] + cell[:, 1]) * n[2] + cell[:, 2], return_index=True)[1]
    return points[first].astype(np.float32)


def write(path, points):
    with open(path, 'wb') as fh:
        fh.write(('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                  f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA binary\n').encode())
        fh.write(points.tobytes())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    p.add_argument('--world', default=os.path.join(get_package_share_directory('campus_gyor_gz_gazebo'), 'worlds', 'campus_gyor.sdf'))
    p.add_argument('--lanelet', help='lanelet2 map: only what is near its lanes')
    p.add_argument('--spacing', type=float, default=0.4, help='between the points [m]')
    p.add_argument('--reach', type=float, default=80.0, help='distance from the lanes [m]')
    a = p.parse_args()
    points = pointcloud(a.world, os.path.join(get_package_share_directory('campus_gyor_gz_description'), 'models'),
                        a.lanelet, a.spacing, a.reach)
    write(a.out, points)
    print(f'{len(points)} points, {os.path.getsize(a.out) / 1e6:.0f} MB in {a.out}')


if __name__ == '__main__':
    main()
