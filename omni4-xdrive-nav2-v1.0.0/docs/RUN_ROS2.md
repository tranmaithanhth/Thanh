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


## HMI tích hợp MANUAL / AUTO (A* + DWA hoặc TEB)

Từ phiên bản này, **không cần mở send_goal.py để chạy tự động**.
HMI tích hợp hai action client Nav2:

1. \`/compute_path_to_pose\`: nhận điểm đích và tạo đường A* với \`planner_id=GridBased\`.
2. \`/follow_path\`: bám đường bằng \`controller_id=DWB\` (DWA-family)
   hoặc \`controller_id=OmniTEB\` (TEB rút gọn, không phải upstream TEB).

### Cập nhật và biên dịch trên Ubuntu 22.04

Giữ nguyên thư mục ROS 2 Humble; terminal mới không source ROS Noetic:

    cd ~/ackermann_humble_ws/Thanh
    git pull --ff-only origin main
    cd omni4-xdrive-nav2-v1.0.0/ros2_ws
    source /opt/ros/humble/setup.bash
    sudo apt install -y python3-tk python3-matplotlib
    colcon build --symlink-install --packages-select omni4_nav
    source install/setup.bash
    ros2 run omni4_nav hmi.py

Nếu ROS báo **No executable found**, kiểm tra:

    ls -l install/omni4_nav/lib/omni4_nav/hmi.py
    grep -n "install(PROGRAMS" src/omni4_nav/CMakeLists.txt

Cách chạy trực tiếp nếu cần thử giao diện:

    python3 src/omni4_nav/scripts/hmi.py

### Chế độ MANUAL

- Nhấn \`BẬT MANUAL\` để sử dụng thanh trượt vx, vy, wz.
- Nhấn \`DỪNG MANUAL\` để gửi lệnh vận tốc 0 một lần và nhường /cmd_vel
  cho Nav2 khi sử dụng AUTO.
- Không được chạy một bộ teleop hoặc action FollowPath bên ngoài đồng thời
  với HMI đang điều khiển robot.

### Chế độ AUTO

1. Bảo đảm planner_server, controller_server và map_server đều \`active [3]\`:

       ros2 lifecycle get /planner_server
       ros2 lifecycle get /controller_server
       ros2 lifecycle get /map_server

2. Trên HMI, chọn \`DWA — DWB (Nav2)\` hoặc \`TEB — OmniTEB (rút gọn)\`.
3. Nhập tọa độ đích \`X = 4.0\`, \`Y = 3.4\` và \`yaw = 0\` độ, hoặc
   **click đúp trên đồ thị XY** để chọn điểm đích.
4. Nhấn \`CHẠY TỰ ĐỘNG\`. HMI sẽ tạo đường A* và chạy controller đã chọn.
5. Theo dõi đường A* (nét đứt) và đường robot thực (nét liền).
6. Nhấn \`HỦY TỰ ĐỘNG\` để gửi action cancel tới Nav2; đợi Nav2 xác
   nhận kết thúc trước khi đổi về điều khiển MANUAL hoặc đóng HMI.
7. Có thể nhấn \`LƯU CSV\` để lưu vị trí, vận tốc đo, lệnh vận tốc và mô-men
   ảo tại từng bánh vào \`~/omni4_logs/\`.

**Quan trọng:** Chỉ HMI quản lý những action do chính HMI tạo.
Nếu bạn chạy \`ros2 run omni4_nav send_goal.py\` ở terminal khác thì nút
\`HỦY TỰ ĐỘNG\` trên HMI **không thể hủy goal của terminal đó**. Không chạy
đồng thời hai phương thức điều khiển.

**Lưu ý nghiên cứu:** DWB là local planner thuộc họ DWA. OmniTEB là plugin
tối ưu quỹ đạo rút gọn do dự án xây dựng, không tương đương TEB đầy đủ.
Mục tiêu mặc định nằm trong bản đồ phẳng 10 m × 10 m.
