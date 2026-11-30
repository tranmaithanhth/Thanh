#!/usr/bin/env python3
"""Generate binary PGM (P5) + YAML Nav2 occupancy map for flat.world.

PGM row zero is map top (+y), whereas map_server map origin is lower left.
The y direction is reversed during rasterization to match Gazebo coordinates.
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
directory = ROOT / 'ros2_ws/src/omni4_nav/maps'
directory.mkdir(parents=True, exist_ok=True)
resolution = 0.1
size = 100
origin = -5.0
obstacles = [(-1.0, 0.4, 0.66), (0.7, -0.8, 0.68), (1.6, 1.5, 0.64)]
pixels = bytearray()
for row in range(size):
    y = origin + (size - 1 - row + 0.5) * resolution
    for col in range(size):
        x = origin + (col + 0.5) * resolution
        blocked = (
            abs(x) > 4.85 or abs(y) > 4.85 or
            any((x-a)**2 + (y-b)**2 <= radius**2
                for a,b,radius in obstacles)
        )
        pixels.append(0 if blocked else 254)
header = f'P5\n{size} {size}\n255\n'.encode('ascii')
(directory / 'arena.pgm').write_bytes(header + bytes(pixels))
(directory / 'arena.yaml').write_text(
    'image: arena.pgm\nmode: trinary\nresolution: 0.1\n'
    'origin: [-5.0, -5.0, 0.0]\nnegate: 0\n'
    'occupied_thresh: 0.65\nfree_thresh: 0.196\n',
    encoding='utf-8'
)
print('Generated Nav2 PGM P5 occupancy map in', directory)
