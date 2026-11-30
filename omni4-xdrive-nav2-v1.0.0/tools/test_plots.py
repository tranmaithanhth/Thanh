#!/usr/bin/env python3
"""Offline QA for HMI chart export and shared obstacle geometry.

Uses only matplotlib in a headless backend, no ROS runtime required.
"""
import csv
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

os.environ.setdefault("MPLBACKEND", "Agg")
ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "ros2_ws/src/omni4_nav"
sys.path.insert(0, str(PKG / "scripts"))
from plotting import (FIELDS, load_scenario, load_matlab_csv, tuples_to_rows,
                      metrics, export_png_set)

scenario = load_scenario()
assert len(scenario["obstacles"]) == 3
assert [tuple(round(o[k], 4) for k in ("x", "y", "radius"))
        for o in scenario["obstacles"]] == [
            (-1., .4, .66), (.7, -.8, .68), (1.6, 1.5, .64)]
assert scenario["bounds"] == [-5,5,-5,5]
assert abs(scenario["robot_radius_m"]-.32) < 1e-9

world = ET.parse(PKG / "worlds/flat.world").getroot()
world_obs = {}
for model in world.findall(".//model"):
    name = model.get("name", "")
    if not name.startswith("obstacle_"):
        continue
    pose = [float(x) for x in model.find("pose").text.split()]
    r = float(model.find(".//cylinder/radius").text)
    world_obs[name] = (pose[0], pose[1], r)
assert len(world_obs) == 3
for i, obs in enumerate(scenario["obstacles"], start=1):
    actual = world_obs[f"obstacle_{i}"]
    expect = (obs["x"], obs["y"], obs["radius"])
    assert all(abs(a-b)<1e-10 for a,b in zip(actual,expect)),(i,actual,expect)
print("PASS: Gazebo model obstacles match canonical scenario.json")

rows = []
for i in range(100):
    t = i * 0.10
    x = -4 + .065*i
    y = -3.3 + .052*i
    vx = .65
    vy = .52
    speed = math.hypot(vx, vy)
    assert speed > .0
    rows.append((t, x, y, 0.0, vx, vy, 0.0, .65, .52, 0.0,
                 .14, .16, .13, .12))
source = tuples_to_rows(rows)
assert len(source)==100 and source[0]["t_s"]==0
assert set(FIELDS).issubset(source[0])
measure = metrics(source,scenario)
assert measure["samples"] == 100 and measure["distance_m"] > 0

with TemporaryDirectory() as temp:
    temp = Path(temp)
    path = temp/"omni4_dwa.csv"
    with path.open("w",newline="",encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "time_s","x_m","y_m","yaw_rad","vx_m_s","vy_m_s","wz_rad_s",
            "vx_ref","vy_ref","wz_ref",
            "tau_fl_nm","tau_fr_nm","tau_rl_nm","tau_rr_nm"
        ])
        writer.writerows(rows)
    matlab=load_matlab_csv(path)
    assert len(matlab)==100 and matlab[20]["x_m"]==source[20]["x_m"]
    assert abs(matlab[1]["vx_cmd_m_s"]-.65)<1e-8
    # MATLAB+ROS trajectory lines and exact obstacle circles on same axes.
    data={"ROS DWA (DWB)":source,"MATLAB DWA":matlab}
    paths={"ROS DWB":[(-4,-3.3),(-3,-2.8),(3,2.5),(4,3.4)]}
    pngs,stat=export_png_set(temp/"graphs", data,scenario,paths,scenario["goal"],"test")
    assert len(pngs)==7 and all(p.stat().st_size > 5000 for p in pngs)
    from PIL import Image
    for path in pngs:
        with Image.open(path) as img:
            assert img.width>1200 and img.height>1000
    assert stat.is_file()
    with stat.open(encoding="utf-8-sig") as f:
        table=list(csv.DictReader(f))
    assert len(table)==2 and all(float(r["distance_m"])>0 for r in table)
    print("PASS: MATLAB/ROS CSV normalization, 7 PNG exports, metrics CSV")

print("ALL OMNI4 PLOTTING TESTS PASSED")
