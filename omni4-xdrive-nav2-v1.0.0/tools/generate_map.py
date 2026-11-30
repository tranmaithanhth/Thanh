#!/usr/bin/env python3
"""Generate binary PGM (P5) + YAML Nav2 occupancy map for flat.world.

PGM row zero is map top (+y), whereas map_server map origin is lower left.
The y direction is reversed during rasterization to match Gazebo coordinates.
"""
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parents[1]
directory = ROOT / 'ros2_ws/src/omni4_nav/maps'
directory.mkdir(parents=True, exist_ok=True)
scenario=json.loads((ROOT/'ros2_ws/src/omni4_nav/config/scenario.json').read_text(encoding='utf-8'))
bounds=scenario['bounds']
resolution=float(scenario['resolution_m'])
width=int(round((bounds[1]-bounds[0])/resolution))
height=int(round((bounds[3]-bounds[2])/resolution))
assert width == height, 'Current map generator assumes square grids'
size=width
origin_x=float(bounds[0]);origin_y=float(bounds[2])
obstacles=[(float(o['x']),float(o['y']),float(o['radius'])) for o in scenario['obstacles']]
pixels = bytearray()
for row in range(size):
    y = origin_y + (size - 1 - row + 0.5) * resolution
    for col in range(size):
        x = origin_x + (col + 0.5) * resolution
        blocked = (
            x < bounds[0]+0.15 or x > bounds[1]-0.15 or y < bounds[2]+0.15 or y > bounds[3]-0.15 or
            any((x-a)**2 + (y-b)**2 <= radius**2
                for a,b,radius in obstacles)
        )
        pixels.append(0 if blocked else 254)
header = f'P5\n{size} {size}\n255\n'.encode('ascii')
(directory / 'arena.pgm').write_bytes(header + bytes(pixels))
(directory / 'arena.yaml').write_text(
    'image: arena.pgm\nmode: trinary\nresolution: 0.1\n'
    f'origin: [{origin_x}, {origin_y}, 0.0]\\nnegate: 0\\n'
    'occupied_thresh: 0.65\nfree_thresh: 0.196\n',
    encoding='utf-8'
)
print('Generated Nav2 PGM P5 occupancy map in', directory)
