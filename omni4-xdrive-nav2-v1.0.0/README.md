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
