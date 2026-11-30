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

1. `/compute_path_to_pose`: nhận điểm đích và tạo đường A* với `planner_id=GridBased`.
2. `/follow_path`: bám đường bằng `controller_id=DWB` (DWA-family)
   hoặc `controller_id=OmniTEB` (TEB rút gọn, không phải upstream TEB).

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

- Nhấn `BẬT MANUAL` để sử dụng thanh trượt vx, vy, wz.
- Nhấn `DỪNG MANUAL` để gửi lệnh vận tốc 0 một lần và nhường /cmd_vel
  cho Nav2 khi sử dụng AUTO.
- Không được chạy một bộ teleop hoặc action FollowPath bên ngoài đồng thời
  với HMI đang điều khiển robot.

### Chế độ AUTO

1. Bảo đảm planner_server, controller_server và map_server đều `active [3]`:

       ros2 lifecycle get /planner_server
       ros2 lifecycle get /controller_server
       ros2 lifecycle get /map_server

2. Trên HMI, chọn `DWA — DWB (Nav2)` hoặc `TEB — OmniTEB (rút gọn)`.
3. Nhập tọa độ đích `X = 4.0`, `Y = 3.4` và `yaw = 0` độ, hoặc
   **click đúp trên đồ thị XY** để chọn điểm đích.
4. Nhấn `CHẠY TỰ ĐỘNG`. HMI sẽ tạo đường A* và chạy controller đã chọn.
5. Theo dõi đường A* (nét đứt) và đường robot thực (nét liền).
6. Nhấn `HỦY TỰ ĐỘNG` để gửi action cancel tới Nav2; đợi Nav2 xác
   nhận kết thúc trước khi đổi về điều khiển MANUAL hoặc đóng HMI.
7. Có thể nhấn `LƯU CSV` để lưu vị trí, vận tốc đo, lệnh vận tốc và mô-men
   ảo tại từng bánh vào `~/omni4_logs/`.

**Quan trọng:** Chỉ HMI quản lý những action do chính HMI tạo.
Nếu bạn chạy `ros2 run omni4_nav send_goal.py` ở terminal khác thì nút
`HỦY TỰ ĐỘNG` trên HMI **không thể hủy goal của terminal đó**. Không chạy
đồng thời hai phương thức điều khiển.

**Lưu ý nghiên cứu:** DWB là local planner thuộc họ DWA. OmniTEB là plugin
tối ưu quỹ đạo rút gọn do dự án xây dựng, không tương đương TEB đầy đủ.
Mục tiêu mặc định nằm trong bản đồ phẳng 10 m × 10 m.


## Xuất đồ thị so sánh ROS 2 và MATLAB (6 đồ thị + vật cản thật)

**Từ bản cập nhật 30/11/2026**, HMI có 6 panel đồ thị:

1. Quỹ đạo XY với đường A*, quỹ đạo ROS DWB, ROS OmniTEB, MATLAB DWA,
   MATLAB TEB và ba vật cản tròn; tâm/radius và vòng bảo vệ có tỷ lệ 1:1.
2. Tốc độ tịnh tiến $\sqrt{v_x^2+v_y^2}$.
3. Vận tốc thân $v_x,v_y$.
4. Vận tốc góc $\omega_z$ và tham chiếu $\omega_{\rm ref}$.
5. Lệnh vận tốc $v_{x,\rm ref},v_{y,\rm ref}$.
6. Mô-men bốn bánh FL, FR, RL, RR.

Dữ liệu hình học **dùng chung** từ
`ros2_ws/src/omni4_nav/config/scenario.json`:

| Vật cản | Tâm X (m) | Tâm Y (m) | Bán kính (m) |
|---|---:|---:|---:|
| Obstacle 1 | -1.0 | 0.4 | 0.66 |
| Obstacle 2 | 0.7 | -0.8 | 0.68 |
| Obstacle 3 | 1.6 | 1.5 | 0.64 |

Bán kính robot 0.32 m; vùng dự phòng 0.08 m. Hình tròn đặc
là kích thước vật cản vật lý; đường tròn nét đứt là vùng an toàn
`r_vatcan + 0.32 + 0.08`. Trục X và Y được đặt cùng thang đo,
để vật cản không bị méo hình.

### Cập nhật HMI và module đồ thị

Trong Terminal **khác Terminal chạy Gazebo**:

    cd ~/ackermann_humble_ws/Thanh
    git pull --ff-only origin main
    cd omni4-xdrive-nav2-v1.0.0/ros2_ws
    source /opt/ros/humble/setup.bash
    sudo apt install -y python3-tk python3-matplotlib
    colcon build --symlink-install --packages-select omni4_nav
    source install/setup.bash
    ros2 run omni4_nav hmi.py

Từ mã nguồn, HMI có thể chạy trực tiếp nếu cần:

    python3 src/omni4_nav/scripts/hmi.py

**Không chạy HMI cũ từ một Terminal đã source workspace cũ** nếu bạn muốn
dùng phần mới. Trong trường hợp HMI không thấy module `plotting`,
kiểm tra `install/omni4_nav/lib/omni4_nav/plotting.py` và build lại.

### Trình tự so sánh trên cùng bản đồ

1. Chạy `ros2 launch omni4_nav sim_nav.launch.py` trong Terminal Gazebo.
2. Trên HMI, chọn `AUTO DWA — DWB (Nav2)`, nhập đích (4.0, 3.4),
   chạy đến khi kết thúc. Dữ liệu lần chạy được giữ riêng.
3. Reset robot về cùng vị trí (-4.0, -3.3), yaw=0 (restart mô phỏng
   là phương pháp chắc chắn), rồi chọn `AUTO TEB — OmniTEB`.
4. Trong MATLAB, ở thư mục `matlab`, chạy `run_demo`.
   Mã tạo hai CSV `matlab/results/omni4_dwa.csv` và
   `matlab/results/omni4_teb.csv`, đồng thời xuất 6 hình MATLAB 300 DPI.
5. Trên HMI, nhấn `NẠP CSV MATLAB/ROS`, chọn cả hai CSV.
   Đồ thị XY và dữ liệu theo thời gian sẽ chồng kết quả của 4 thí nghiệm.
6. Nhấn `XUẤT 6 ĐỒ THỊ PNG`. HMI lưu tại:

       ~/omni4_logs/compare_YYYYMMDD_HHMMSS/
         omni4_MATLAB_ROS2_00_tong_hop_6_do_thi.png
         omni4_MATLAB_ROS2_01_quy_dao_vat_can.png
         omni4_MATLAB_ROS2_02_toc_do_tinh_tien.png
         omni4_MATLAB_ROS2_03_van_toc_vx_vy.png
         omni4_MATLAB_ROS2_04_van_toc_goc.png
         omni4_MATLAB_ROS2_05_lenh_dieu_khien.png
         omni4_MATLAB_ROS2_06_mo_men_bon_banh.png
         omni4_MATLAB_ROS2_chi_tieu_danh_gia.csv
         ros_dwa_dwb.csv, ros_teb_omniteb.csv
         matlab_dwa.csv, matlab_teb.csv  (nếu đã nạp)

**Bảng chỉ tiêu** tính từ mẫu thực gồm tổng thời gian, chiều dài quỹ đạo,
sai lệch vị trí cuối, khoảng cách hình học nhỏ nhất tới biên vật cản
(sau khi trừ bán kính robot), vận tốc trung bình và vận tốc cực đại.

Lưu ý:
- Đây là so sánh kết quả từ **hai hệ mô phỏng riêng biệt**, không tự động
  chứng minh tương đương lực tiếp xúc hay tối ưu của local planner.
- DWB là thuật toán họ DWA, OmniTEB là bản rút gọn nghiên cứu.
- DWA/TEB MATLAB dùng planner riêng, tần số cập nhật và lưới khác Nav2.
- Để so sánh định lượng tốt cần thống nhất trạng thái đầu, đích, điều kiện
  vật cản và đồng bộ mốc thời gian; HMI đặt t=0 tại đầu mỗi bản ghi.
- Khi Gazebo đã khởi động với ba vật cản đúng vị trí thì **không cần**
  khởi động lại Gazebo chỉ để nhận giao diện HMI/đồ thị mới.

### So sánh khi phải khởi động lại Gazebo giữa hai lượt chạy

Nếu cần restart Gazebo để đưa robot về vị trí xuất phát, HMI sẽ mất dữ liệu
lần chạy trước khi bạn đóng cửa sổ. Vì vậy:

1. Chạy ROS DWA, nhấn `XUẤT 6 ĐỒ THỊ PNG` để lưu `ros_dwa_dwb.csv`.
2. Đóng phiên đó; khởi động lại Gazebo và HMI để robot trở về (-4,-3.3).
3. Chạy ROS OmniTEB, rồi nhấn `NẠP CSV MATLAB/ROS` và chọn CSV ROS DWA
   đã lưu ở bước 1, cộng với hai CSV MATLAB từ `run_demo`.
4. Nhấn `XUẤT 6 ĐỒ THỊ PNG` lần nữa để có ảnh so sánh hai local planner
   trong cùng mặt bằng và cùng tọa độ vật cản.

Mọi kết quả được lưu ở `~/omni4_logs/compare_YYYYMMDD_HHMMSS/`.
Lựa chọn reset này không thay đổi mô hình hoặc tham số của hai bộ planner.


## OmniTEB FollowPath ABORTED (HMI báo trạng thái 6)

Biểu hiện:

    Đã có đường A* (233 điểm). Đang gửi FollowPath bằng OmniTEB...
    ĐANG TỰ ĐỘNG: A* + OmniTEB
    Điều hướng OmniTEB thất bại; mã trạng thái 6

**Trạng thái 6 = ABORTED**, không phải lỗi tìm A*. Log từ HMI
không chứa nguyên nhân gốc trên ROS 2 Humble. Cần xem Terminal đang chạy
\`ros2 launch omni4_nav sim_nav.launch.py\`, tìm dòng từ \`controller_server\`.

Sửa ở plugin OmniTEB:
- Trước đây local costmap là 5x5 m, dải TEB có lookahead 2.4 m,
  cộng thêm vòng kiểm tra robot ~0.31 m. Dải có thể vươn ra khỏi
  mép costmap và bị từ chối dù không va chạm vật cản thật.
- Nay giới hạn chiều dài dải theo vị trí robot và biên costmap
  (bao gồm robot radius, lưới và khoảng dự phòng).
- Nếu cả dải tối ưu vẫn không an toàn, thử một đoạn A* ngắn 0.35 m
  **chỉ khi đã kiểm tra vùng an toàn**.
- Nếu cả đoạn này không an toàn, trả lỗi có tọa độ điểm bị chặn và
  phạm vi costmap để dễ phân tích; không đi xuyên vật cản.

**Quan trọng:** Plugin là thư viện .so C++. Sau khi cập nhật GitHub,
bạn **phải biên dịch lại và khởi động lại toàn bộ Gazebo/Nav2** để thư
viện được nạp mới. Đóng HMI để không tồn tại một action cũ.

Terminal khởi động:

    cd ~/ackermann_humble_ws/Thanh
    git pull --ff-only origin main
    cd omni4-xdrive-nav2-v1.0.0/ros2_ws
    source /opt/ros/humble/setup.bash
    colcon build --symlink-install --packages-select omni4_nav
    source install/setup.bash
    ros2 launch omni4_nav sim_nav.launch.py

Terminal HMI riêng:

    source /opt/ros/humble/setup.bash
    source ~/ackermann_humble_ws/Thanh/omni4-xdrive-nav2-v1.0.0/ros2_ws/install/setup.bash
    ros2 run omni4_nav hmi.py

Sau đó chọn Auto -> OmniTEB -> (X=4.0, Y=3.4), quan sát đường đi.

Nếu vẫn ABORTED, xuất ngay các dòng sau từ Terminal Gazebo:

    [controller_server] ... OmniTEB:
    [controller_server] ... Controller patience exceeded
    [controller_server] ... Failed to obtain robot pose
    [controller_server] ... Failed to make progress

Nếu muốn lưu log chẩn đoán cho lần chạy tiếp theo, **sau khi đã dừng
phiên Gazebo trước**, có thể khởi động:

    ros2 launch omni4_nav sim_nav.launch.py 2>&1 | tee ~/omni4_nav.log

Sau lỗi:

    grep -Ei "OmniTEB|controller_server.*(error|warn)|patience|pose|progress" ~/omni4_nav.log | tail -n 70

Nếu DWB cũng thất bại khi vừa khởi động, cần kiểm tra
\`ros2 topic echo /scan --once\`, \`ros2 topic echo /odom --once\`
và trạng thái \`ros2 lifecycle get /controller_server\`.
