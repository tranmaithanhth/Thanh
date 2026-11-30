# Omni4 X-drive / MATLAB + ROS 2 Humble + Gazebo Classic 11 + Nav2

Independent v1.0.0 project. All existing Ackermann and TurtleBot3 versions stay unchanged.

Robot: four conventional omni wheels in X-drive configuration, NOT four Mecanum wheels.
Roller direction is free; wheel rolling directions are mounted at 45 degrees.
Wheel order FL, FR, RL, RR; x forward, y left; yaw positive CCW.

J = (1 / (sqrt(2)*r)) *
    [ 1, -1, -(a+b);
      1,  1,  (a+b);
      1,  1, -(a+b);
      1, -1,  (a+b) ]

[omega_FL, omega_FR, omega_RL, omega_RR]' = J*[vx,vy,wz]'.
[vx,vy,wz]' = pinv(J)*omega; body generalized wrench = J'*wheel_torques.

## MATLAB
From the project matlab directory run:

    test_omni4
    run_demo

Requires MATLAB base functions (no extra toolboxes). Generates results CSV and plots.
MATLAB also exports six 300-DPI plots with physical obstacle circles and
safety clearance rings. The same obstacle geometry is used in ROS2.
MATLAB implements ideal omni 6-state dynamics, bounded wheel torques,
RK4 integration, A* route, holonomic DWA, and a TEB-inspired optimization using fminsearch.

## ROS 2
Target: Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11 + Nav2.
ROS package: ros2_ws/src/omni4_nav. Setup instructions will be in docs/RUN_ROS2.md.
Nav2 built-in DWB is the DWA-family option. The included OmniTEB is a custom,
simplified TEB-like Nav2 controller plugin, not upstream ROS TEB or g2o.
Both publish velocity commands with vx, vy and wz.

Gazebo physics: simplified ideal-roller X-drive generalized-wrench model.
The visible wheels do NOT include individually modeled passive roller cylinders.
Use this setup for kinematics, controls and local navigation; do not claim
validated physical traction/slip performance or equal dynamics with Ackermann.

## Report
The report uses the requested four chapters:
1. Tổng quan về hệ thống dẫn đường; DWA, TEB.
2. Mô hình toán của robot di động 4 bánh omni (focus on kinematics).
3. Xây dựng chương trình điều khiển (Nav2 Navigation Stack local planner configuration).
4. Mô phỏng và đánh giá kết quả (MATLAB, ROS 2/Gazebo, metrics; no fabricated trials).

Report sources are in report/ and can be rebuilt to an editable DOCX.

## MATLAB vs ROS2: six matching plots and actual obstacle radii

The MATLAB params, Nav2 map generator, and HMI load config/scenario.json.
Gazebo flat.world contains the same cylinders, verified by automated tests.

| Obstacle | X (m) | Y (m) | Radius (m) |
|---|---:|---:|---:|
| Obstacle 1 | -1.0 | 0.4 | 0.66 |
| Obstacle 2 | 0.7 | -0.8 | 0.68 |
| Obstacle 3 | 1.6 | 1.5 | 0.64 |

The robot footprint radius is 0.32m; safety reserve is 0.08m. Axes are
equally scaled. Dashed circles show inflated clearance, solid circles
show actual physical obstacle size.

After git pull, rebuild and run the HMI:

    cd omni4-xdrive-nav2-v1.0.0/ros2_ws
    source /opt/ros/humble/setup.bash
    colcon build --symlink-install --packages-select omni4_nav
    source install/setup.bash
    ros2 run omni4_nav hmi.py

Use **NẠP CSV MATLAB** to import MATLAB results/omni4_dwa.csv and
results/omni4_teb.csv. Use **XUẤT 6 ĐỒ THỊ PNG** to export:
one composite 6-panel image, six individual 300-DPI PNG files,
source CSVs, a geometry JSON snapshot and a computed metrics CSV, all
under ~/omni4_logs/compare_YYYYMMDD_HHMMSS/.

Six plotted measures: XY A*/DWA/TEB with obstacles, linear speed,
body vx/vy, yaw rate, commanded vx/vy and four wheel torques.
MATLAB run_demo also exports six standalone PNG files in matlab/results/.

Only compare runs from the same start pose and obstacle setup.
DWB/OmniTEB and MATLAB planners are different implementations;
Gazebo uses a virtual wheel-wrench model, not a fully detailed roller contact.
See docs/RUN_ROS2.md for step-by-step instructions.