#!/usr/bin/env python3
"""Offline invariants: 4 conventional omni wheel X-drive, not Mecanum."""
import math
import pathlib
import random
import xml.etree.ElementTree as ET

ROOT=pathlib.Path(__file__).resolve().parents[1]
c=1/math.sqrt(2)
a,b,r=.26,.22,.075
L=a+b
J=[[c/r,-c/r,-c*L/r],
   [c/r,c/r,c*L/r],
   [c/r,c/r,-c*L/r],
   [c/r,-c/r,c*L/r]]
G=[[sum(J[k][i]*J[k][j] for k in range(4)) for j in range(3)] for i in range(3)]
assert all(abs(G[i][j])<1e-8 for i in range(3) for j in range(3) if i!=j),G
for _ in range(400):
    twist=[random.uniform(-1,1) for i in range(3)]
    wheel=[sum(row[i]*twist[i] for i in range(3)) for row in J]
    inverse=[sum(J[k][j]*wheel[k] for k in range(4))/G[j][j] for j in range(3)]
    assert max(abs(twist[i]-inverse[i]) for i in range(3))<1e-9
# Pure lateral must give signed diagonal wheel speeds and no yaw or forward.
w=[row[1] for row in J]
assert w[0]<0 and w[1]>0 and w[2]>0 and w[3]<0
assert abs(sum(w))<1e-12
package=ROOT/'ros2_ws/src/omni4_nav'
for fn in ['package.xml','plugins.xml','models/omni4/model.sdf','worlds/flat.world']:
    path=package/fn
    if path.exists(): ET.parse(path)
readme=(ROOT/'README.md').read_text(encoding='utf-8')
assert 'Mecanum' in readme and 'four' in readme
print('PASS offline kinematics 400 randomized cases and layout sanity')
