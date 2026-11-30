# ROS 2 Humble / Gazebo 11 / Navigation Stack — cách chạy

Chỉ hỗ trợ ROS 2 Humble trên Ubuntu 22.04. Không source ROS Noetic chung terminal.

## Cài phụ thuộc (tại Ubuntu)

Lỗi `Could not find nav2_coreConfig.cmake` cho biết hệ thống thiếu bộ
thư viện lập đường/điều khiển Nav2, không phải lỗi CMake của omni4_nav.

    sudo apt update
    sudo apt install -y \
      ros-humble-navigation2 ros-humble-nav2-bringup \
      ros-humble-nav2-core ros-humble-nav2-costmap-2d \
      ros-humble-gazebo-ros-pkgs ros-humble-gazebo-dev \
      ros-humble-tf2-geometry-msgs python3-yaml

Kiểm tra trước khi biên dịch:

    source /opt/ros/humble/setup.bash
    ros2 pkg prefix nav2_core
    test -f /opt/ros/humble/share/nav2_core/cmake/nav2_coreConfig.cmake && echo "nav2_core OK"

Nếu `ros2 pkg prefix nav2_core` vẫn báo không tìm thấy, chạy
`apt-cache policy ros-humble-nav2-core` và kiểm tra ROS_DISTRO phải là humble.

## Lần đầu

    cd ~/ackermann_humble_ws/Thanh/omni4-xdrive-nav2-v1.0.0
    source /opt/ros/humble/setup.bash
    python3 tools/generate_map.py
    cd ros2_ws
    colcon build --symlink-install --packages-select omni4_nav || exit 1
    source install/setup.bash
    ros2 launch omni4_nav sim_nav.launch.py

Chờ map_server, planner_server, controller_server ACTIVE. Các plugin hoạt động
trong cùng controller_server, plugin ID lần lượt là DWB và OmniTEB.

## Bắt đầu chuyến đi

Terminal khác:

    source /opt/ros/humble/setup.bash
    source ~/ackermann_humble_ws/Thanh/omni4-xdrive-nav2-v1.0.0/ros2_ws/install/setup.bash
    ros2 run omni4_nav send_goal.py --x 4.0 --y 3.4 --planner dwb

Lần thứ hai, reset mô phỏng/robot về điểm khởi tạo, chạy:

    ros2 run omni4_nav send_goal.py --x 4.0 --y 3.4 --planner teb

Lệnh kiểm tra:

    ros2 topic echo /odom --once
    ros2 topic echo /scan --once
    ros2 topic echo /cmd_vel --once
    ros2 topic echo /omni4/wheel_state --once
    ros2 lifecycle get /controller_server
    ros2 action list
    ros2 run tf2_ros tf2_echo odom base_link

## Cấu hình Navigation Stack theo từng khối

- map_server: nạp maps/arena.yaml, occupancy tương ứng world flat.world
- planner_server: GridBased = nav2_navfn_planner/NavfnPlanner với use_astar:true
- controller_server: controller_plugins = [DWB, OmniTEB] (cùng costmap, cùng odom)
- DWB: dwb_core::DWBLocalPlanner; vx_samples, vy_samples, vtheta_samples,
  max/min velocity, acceleration và critics cho robot holonomic
- OmniTEB: omni4_nav/OmniTebController; dải 7 điểm + time gaps, tối ưu tọa độ
  và thời gian, check costmap trước khi xuất vx/vy/wz
- local_costmap: /scan obstacle + inflation + rolling window
- global_costmap: map static + /scan obstacle + inflation
- lifecycle_manager: autostart map/planner/controller

**Không phải TEB chuẩn:** plugin OmniTEB là bộ điều khiển nghiên cứu rút gọn,
không có g2o, homotopy topology search hoặc time-optimal constraints đầy đủ.

## Những điều cần hiểu trước khi đánh giá

1. SDF wheel spheres are approximations; wheel friction is deliberately low.
   A Gazebo plugin injects body wrench derived from virtual X-drive wheel torques.
   This **is not a detailed contact mechanics model** of physical omni rollers.
2. TF map -> odom is static identity (ground truth simulator); not AMCL / SLAM.
3. Simulated Gazebo obstacles and PGM static map are the same three cylinders.
4. MATLAB uses its own A* DWA/TEB approximation, while ROS uses Nav2 Navfn,
   built-in DWB, and an independently implemented TEB-inspired controller.
5. We need real saved run logs to claim achieved time, error, success or collisions.
6. If plugin is not loaded, verify GAZEBO_PLUGIN_PATH and pluginlib_xml;
   inspect CMake compile output and check the installed library paths.


## HMI quan sát và điều khiển thủ công

Cài đặt: `sudo apt install python3-tk python3-matplotlib`.
Sau khi build và source install/setup.bash, chạy:

    ros2 run omni4_nav hmi.py

Giao diện có 3 thanh trượt vx, vy, wz, đồ thị XY/vận tốc và xuất CSV
vào ~/omni4_logs. **Không bật MANUAL khi đang thực hiện FollowPath Nav2**.
Nút DỪNG MANUAL chỉ ngừng phát lệnh thủ công, không hủy Nav2 action.
