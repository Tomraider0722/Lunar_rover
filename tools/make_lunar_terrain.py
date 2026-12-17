#!/usr/bin/env python3
"""Generate a lunar-like heightmap (craters + regolith roughness) as a 16-bit-safe 8-bit PNG.

Gazebo heightmaps need a square image of size 2^n + 1. Output:
src/lunar_rover_gazebo/media/terrain/lunar_height.png
Usage: python3 tools/make_lunar_terrain.py [--seed N] [--size 513]
"""
import argparse
import os

import numpy as np
from PIL import Image


def crater(h, cx, cy, r, depth, rim):
    n = h.shape[0]
    y, x = np.mgrid[0:n, 0:n]
    d = np.hypot(x - cx, y - cy) / r
    bowl = np.where(d < 1.0, -depth * (1 - d ** 2), 0.0)
    ring = rim * depth * np.exp(-((d - 1.1) / 0.25) ** 2)
    h += bowl + ring


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--size', type=int, default=513)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    n = a.size
    h = np.zeros((n, n))
    # Gentle large-scale undulation (multi-octave smooth noise)
    for octave, amp in ((4, 0.6), (8, 0.3), (16, 0.15), (64, 0.03), (128, 0.012)):
        g = rng.standard_normal((octave + 1, octave + 1))
        img = Image.fromarray(g.astype(np.float32), mode='F').resize((n, n), Image.BICUBIC)
        h += amp * np.asarray(img)
    # Craters: many small, few large (power-law sizes), in pixels
    for _ in range(260):
        r = 3 + 40 * rng.random() ** 3
        crater(h, rng.uniform(0, n), rng.uniform(0, n), r, r * 0.12, 0.35)
    # Flat landing pad at the centre so the rover spawns on level ground
    y, x = np.mgrid[0:n, 0:n]
    d = np.hypot(x - n / 2, y - n / 2)
    # flat for 7 m radius (8.55 px/m at 60 m / 513 px), blending out to 14 m
    flat, blend = 60, 60
    w = np.clip((d - flat) / blend, 0, 1)
    w = w * w * (3 - 2 * w)
    h = h * w
    h -= h.min()
    h /= h.max()
    pad = int(h[n // 2, n // 2] * 255) / 255  # PNG is 8-bit: use the quantised value
    print('pad height fraction %.4f -> world z offset %.3f m (size z = 5)' % (pad, -pad * 5))
    world = os.path.join(os.path.dirname(__file__), '..', 'src', 'lunar_rover_gazebo',
                         'worlds', 'lunar_surface.world')
    txt = open(world).read()
    import re
    # Gazebo quirk: the collision heightmap follows the MODEL pose (its <pos> is ignored), while the
    # visual heightmap follows its own <pos> (the model pose is ignored). Both need the same offset.
    z = '%.3f' % (-pad * 5)
    txt = re.sub(r'(<model name="lunar_terrain">\s*<static>true</static>\s*<pose>0 0 )[-\d.]+( 0 0 0</pose>)',
                 lambda m: m.group(1) + z + m.group(2), txt)
    k = txt.index('<visual name="visual">')
    txt = txt[:k] + re.sub(r'(<size>60 60 5</size>\s*<pos>0 0 )[-\d.]+(</pos>)',
                           lambda m: m.group(1) + z + m.group(2), txt[k:])
    open(world, 'w').write(txt)
    out = os.path.join(os.path.dirname(__file__), '..', 'src', 'lunar_rover_gazebo',
                       'media', 'terrain', 'lunar_height.png')
    Image.fromarray((h * 255).astype(np.uint8), mode='L').save(out)
    print('wrote', os.path.abspath(out))


if __name__ == '__main__':
    main()
