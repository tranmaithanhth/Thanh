#!/usr/bin/env python3
"""Research-grade plots for Omni4 MATLAB / ROS2 comparisons.

No ROS imports. Sources: CSV produced by MATLAB run_demo.m, ROS HMI, and
shared config/scenario.json (actual obstacle circles, not inflated sizes).
For PNG export each graph is a separate 300 DPI image; six plots are also
shown in the live Tkinter HMI.
"""
from __future__ import annotations
import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Mapping

from matplotlib.figure import Figure
from matplotlib.patches import Circle

FIELDS = (
    "t_s", "x_m", "y_m", "yaw_rad", "vx_m_s", "vy_m_s", "wz_rad_s",
    "vx_cmd_m_s", "vy_cmd_m_s", "wz_cmd_rad_s",
    "tau_fl_nm", "tau_fr_nm", "tau_rl_nm", "tau_rr_nm"
)
CSV_ALIASES = {
    "t_s": ("t_s", "time_s", "t"),
    "x_m": ("x_m", "x"),
    "y_m": ("y_m", "y"),
    "yaw_rad": ("yaw_rad", "yaw"),
    "vx_m_s": ("vx_m_s", "vx"),
    "vy_m_s": ("vy_m_s", "vy"),
    "wz_rad_s": ("wz_rad_s", "wz"),
    "vx_cmd_m_s": ("vx_cmd_m_s", "vx_ref"),
    "vy_cmd_m_s": ("vy_cmd_m_s", "vy_ref"),
    "wz_cmd_rad_s": ("wz_cmd_rad_s", "wz_ref"),
    "tau_fl_nm": ("tau_fl_nm", "tau_FL"),
    "tau_fr_nm": ("tau_fr_nm", "tau_FR"),
    "tau_rl_nm": ("tau_rl_nm", "tau_RL"),
    "tau_rr_nm": ("tau_rr_nm", "tau_RR"),
}
PANEL_NAMES = (
    "01_quy_dao_vat_can",
    "02_toc_do_tinh_tien",
    "03_van_toc_vx_vy",
    "04_van_toc_goc",
    "05_lenh_dieu_khien",
    "06_mo_men_bon_banh",
)
TITLE = (
    "Quỹ đạo XY: A* / DWA / TEB / vật cản",
    "Tốc độ tịnh tiến theo thời gian",
    "Vận tốc thân vx và vy",
    "Vận tốc góc wz",
    "Lệnh điều khiển vx_ref / vy_ref",
    "Mô-men bốn bánh FL / FR / RL / RR",
)
WHEEL_FIELDS = ("tau_fl_nm", "tau_fr_nm", "tau_rl_nm", "tau_rr_nm")
WHEEL_NAMES = ("FL", "FR", "RL", "RR")


def load_scenario(path=None):
    """Read the single shared scenario used to generate the Gazebo/Nav2 map."""
    candidates = []
    if path is not None:
        candidates.append(Path(path))
    candidates.append(Path(__file__).resolve().parent.parent / "config" / "scenario.json")
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(Path(get_package_share_directory("omni4_nav"))
                          / "config" / "scenario.json")
    except (ImportError, LookupError, EnvironmentError):
        pass
    for candidate in candidates:
        if candidate.is_file():
            data = json.loads(candidate.read_text(encoding="utf-8"))
            validate_scenario(data)
            return data
    raise FileNotFoundError(
        "Cannot locate omni4_nav/config/scenario.json; source/install Omni4 package."
    )


def validate_scenario(scenario):
    bounds = scenario["bounds"]
    assert len(bounds) == 4 and bounds[0] < bounds[1] and bounds[2] < bounds[3]
    assert len(scenario["start"]) == 3 and len(scenario["goal"]) == 3
    assert scenario["robot_radius_m"] > 0 and scenario["safety_margin_m"] >= 0
    for obs in scenario["obstacles"]:
        assert math.isfinite(float(obs["x"])) and math.isfinite(float(obs["y"]))
        assert float(obs["radius"]) > 0
    return True


def load_matlab_csv(filename):
    """Import MATLAB run_demo.m 14 columns, reject incompatible spreadsheets."""
    filename = Path(filename)
    with filename.open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.DictReader(handle)
        aliases = {}
        headings = set(reader.fieldnames or [])
        for key in FIELDS:
            match = next((h for h in CSV_ALIASES[key] if h in headings), None)
            if match is not None:
                aliases[key] = match
        required = ("t_s", "x_m", "y_m", "vx_m_s", "vy_m_s", "wz_rad_s")
        missing = [k for k in required if k not in aliases]
        if missing:
            raise ValueError(
                f"CSV không phải dữ liệu Omni4 MATLAB/ROS. Thiếu cột: {missing}"
            )
        rows = []
        for n, row in enumerate(reader, start=2):
            if not any((x or "").strip() for x in row.values()):
                continue
            sample = {}
            for key in FIELDS:
                column = aliases.get(key)
                try:
                    sample[key] = float(row[column]) if column and row.get(column) else math.nan
                except (TypeError, ValueError) as ex:
                    raise ValueError(f"{filename.name}: dòng {n}, cột {column}: {ex}")
            if not all(math.isfinite(sample[k]) for k in required):
                raise ValueError(f"{filename.name}: dòng {n} chứa vị trí/giờ không hợp lệ.")
            rows.append(sample)
    if not rows:
        raise ValueError(f"{filename.name}: không có mẫu dữ liệu.")
    zero = rows[0]["t_s"]
    for row in rows:
        row["t_s"] -= zero
    return rows


def tuples_to_rows(samples):
    """Convert the HMI's legacy fixed-order 14-element tuples to dictionaries."""
    result = []
    for sample in samples:
        if len(sample) != len(FIELDS):
            raise ValueError(f"Expected {len(FIELDS)} values per ROS sample.")
        result.append(dict(zip(FIELDS, map(float, sample))))
    if result:
        start = result[0]["t_s"]
        for item in result:
            item["t_s"] -= start
    return result


def save_csv(path, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k, math.nan) for k in FIELDS})
    return path


def _xy(ax, datasets, scenario, routes, goal):
    bounds = scenario["bounds"]
    for obs in scenario["obstacles"]:
        x, y, radius = (float(obs[k]) for k in ("x", "y", "radius"))
        ax.add_patch(Circle(
            (x, y), radius=radius, facecolor="#f0b18d",
            edgecolor="#b25a31", linewidth=1.25, alpha=.55
        ))
        ax.add_patch(Circle(
            (x, y),
            radius=radius + scenario["robot_radius_m"] + scenario["safety_margin_m"],
            fill=False, edgecolor="#b25a31", alpha=.38, linestyle="--",
            linewidth=.85
        ))
        ax.plot(x, y, marker="+", color="#7f3525", markersize=6)
        ax.annotate(
            f"{obs['name']}\n({x:g}, {y:g})  r={radius:g} m",
            xy=(x, y), xytext=(6, 6), textcoords="offset points",
            fontsize=7, color="#71361c", weight="normal"
        )
    for label, path in routes.items():
        if len(path) >= 2:
            ax.plot(
                [p[0] for p in path], [p[1] for p in path],
                linestyle="--", linewidth=1.6, label=f"A* {label}"
            )
    for label, rows in datasets.items():
        if rows:
            ax.plot(
                [row["x_m"] for row in rows], [row["y_m"] for row in rows],
                label=label, linewidth=1.8
            )
            ax.plot(rows[-1]["x_m"], rows[-1]["y_m"], "o", markersize=4)
    start = scenario["start"]
    end = goal if goal is not None else scenario["goal"]
    ax.plot(start[0], start[1], "g^", markersize=7, label="Xuất phát")
    ax.plot(end[0], end[1], "r*", markersize=11, label="Đích")
    ax.set_xlim(bounds[0], bounds[1])
    ax.set_ylim(bounds[2], bounds[3])
    # Crucial: equal units, so circles have true physical radius in metres.
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.legend(loc="best", fontsize=7, ncol=2)


def _draw_time(ax, datasets, fields, labels, units, dashed_cmd=False):
    any_series = False
    for dataset_name, rows in datasets.items():
        if not rows:
            continue
        t0 = rows[0]["t_s"]
        ts = [r["t_s"]-t0 for r in rows]
        for field, label in zip(fields, labels):
            xy = [
                (t, row.get(field, math.nan))
                for t, row in zip(ts, rows)
                if math.isfinite(row.get(field, math.nan))
            ]
            if not xy:
                continue
            t, v = zip(*xy)
            ax.plot(
                t, v, "--" if dashed_cmd else "-",
                linewidth=1.25, label=f"{dataset_name}: {label}"
            )
            any_series = True
    ax.set_xlabel("Thời gian từ lúc bắt đầu [s]")
    ax.set_ylabel(units)
    if any_series:
        ax.legend(loc="best", fontsize=7, ncol=2)


def draw_panel(ax, index, datasets, scenario, routes=None, goal=None):
    routes = routes or {}
    ax.clear()
    ax.grid(True, alpha=.26)
    ax.set_title(TITLE[index], fontsize=10, fontweight="bold")
    if index == 0:
        _xy(ax, datasets, scenario, routes, goal)
    elif index == 1:
        # Compute sqrt(vx^2+vy^2) in body frame (not sqrt(vx^2+vy^2+wz^2)).
        speed_data = {
            name: [{**row, "_speed": math.hypot(row["vx_m_s"], row["vy_m_s"])}
                   for row in rows]
            for name, rows in datasets.items()
        }
        _draw_time(ax, speed_data, ("_speed",), ("|v|",), "m/s")
    elif index == 2:
        _draw_time(ax, datasets, ("vx_m_s", "vy_m_s"), ("vx", "vy"), "m/s")
    elif index == 3:
        _draw_time(ax, datasets, ("wz_rad_s", "wz_cmd_rad_s"),
                   ("wz", "wz_ref"), "rad/s")
    elif index == 4:
        _draw_time(ax, datasets, ("vx_cmd_m_s", "vy_cmd_m_s"),
                   ("vx_ref", "vy_ref"), "m/s", dashed_cmd=True)
    elif index == 5:
        _draw_time(ax, datasets, WHEEL_FIELDS, WHEEL_NAMES, "Nm")
    return ax


def create_dashboard_figure():
    fig = Figure(figsize=(13.5, 8.0), dpi=100)
    axes = list(fig.subplots(2, 3).flatten())
    fig.subplots_adjust(left=.065, right=.985, top=.93, bottom=.07,
                        hspace=.45, wspace=.34)
    return fig, axes


def draw_dashboard(axes, datasets, scenario, routes=None, goal=None):
    for n, axis in enumerate(axes):
        draw_panel(axis, n, datasets, scenario, routes, goal)


def _safe_filename(name):
    return "".join(ch if ch.isalnum() or ch in "-_." else "_"
                   for ch in name).strip("._")


def metrics(rows, scenario, goal=None):
    """Geometric XY metrics; not proof of contact forces or physical collisions."""
    if not rows:
        return {}
    distance = sum(math.hypot(b["x_m"] - a["x_m"], b["y_m"] - a["y_m"])
                   for a, b in zip(rows, rows[1:]))
    goal = goal if goal is not None else scenario["goal"]
    end = rows[-1]
    clearance = min(
        math.hypot(row["x_m"]-obs["x"], row["y_m"]-obs["y"])
        - obs["radius"] - scenario["robot_radius_m"]
        for row in rows for obs in scenario["obstacles"]
    ) if scenario["obstacles"] else math.nan
    speed = [math.hypot(row["vx_m_s"], row["vy_m_s"]) for row in rows]
    return {
        "samples": len(rows),
        "duration_s": rows[-1]["t_s"] - rows[0]["t_s"],
        "distance_m": distance,
        "final_position_error_m": math.hypot(
            end["x_m"]-goal[0], end["y_m"]-goal[1]),
        "min_geometric_clearance_m": clearance,
        "mean_speed_m_s": sum(speed)/len(speed),
        "max_speed_m_s": max(speed),
    }


def export_png_set(folder, datasets, scenario, routes=None, goal=None,
                   prefix="omni4"):
    """Export one 6-panel PNG, six individual PNGs and dataset metrics CSV."""
    if not any(datasets.values()):
        raise ValueError("Chưa có dữ liệu ROS hoặc MATLAB để xuất đồ thị.")
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    prefix = _safe_filename(prefix)
    fig, axes = create_dashboard_figure()
    draw_dashboard(axes, datasets, scenario, routes, goal)
    pngs = []
    overview = folder / f"{prefix}_00_tong_hop_6_do_thi.png"
    fig.savefig(overview, dpi=220, bbox_inches="tight")
    pngs.append(overview)
    for i, name in enumerate(PANEL_NAMES):
        fig = Figure(figsize=(8.3, 6.1), dpi=100)
        ax = fig.add_subplot(111)
        draw_panel(ax, i, datasets, scenario, routes, goal)
        fig.subplots_adjust(left=.12, right=.97, bottom=.12, top=.92)
        name = folder / f"{prefix}_{name}.png"
        fig.savefig(name, dpi=300, bbox_inches="tight")
        pngs.append(name)
    # Keep the exact obstacle geometry alongside exported figures for reports.
    (folder / f"{prefix}_kich_thuoc_vat_can.json").write_text(
        json.dumps(scenario, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8"
    )
    stats_path = folder / f"{prefix}_chi_tieu_danh_gia.csv"
    keys = ("source", "samples", "duration_s", "distance_m",
            "final_position_error_m", "min_geometric_clearance_m",
            "mean_speed_m_s", "max_speed_m_s")
    with stats_path.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        for label, rows in datasets.items():
            if rows:
                writer.writerow({"source": label, **metrics(rows, scenario, goal)})
    return pngs, stats_path
