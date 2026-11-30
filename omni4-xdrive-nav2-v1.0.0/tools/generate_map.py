#!/usr/bin/env python3
"""Generate a 2D Nav2 occupancy map matching the Gazebo flat-world obstacles.
The file is written as ASCII PGM P2, understood by map loaders, for textual git.
Coordinates: origin bottom left (-5,-5), res 0.10m, 100 by 100 pixels.
"""
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
d=ROOT/'ros2_ws/src/omni4_nav/maps'
d.mkdir(parents=True,exist_ok=True)
res=.10;n=100;origin=-5.0
obs=[(-1.0,.4,.66),(.7,-.8,.68),(1.6,1.5,.64)]
vals=[]
for py in range(n):
    for px in range(n):
        x=origin+(px+.5)*res;y=origin+(py+.5)*res
        blocked=(abs(x)>4.85 or abs(y)>4.85 or any(
            (x-a)**2+(y-b)**2<=rr**2 for a,b,rr in obs))
        vals.append("0" if blocked else "254")
header=f"P2\n{n} {n}\n255\n"
(d/'arena.pgm').write_text(header+"\n".join(
    " ".join(vals[i:i+n]) for i in range(0,len(vals),n))+"\n",encoding='ascii')
(d/'arena.yaml').write_text("image: arena.pgm\nmode: trinary\nresolution: 0.1\n"
  "origin: [-5.0, -5.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n"
  "free_thresh: 0.196\n",encoding='utf-8')
print('Generated',d/'arena.pgm')
