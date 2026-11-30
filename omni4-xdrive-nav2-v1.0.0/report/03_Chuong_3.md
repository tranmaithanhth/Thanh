# CHƯƠNG 3. XÂY DỰNG CHƯƠNG TRÌNH ĐIỀU KHIỂN

## 3.1. Yêu cầu hệ thống

Hệ thống điều khiển robot bốn bánh omni phải tạo được chuyển động độc lập theo ba thành phần vận tốc thân, tiếp nhận đường đi toàn cục, kiểm tra vật cản trong phạm vi quan sát và chuyển lệnh từ bộ lập quỹ đạo thành tín hiệu cho mô hình truyền động. Cấu trúc phần mềm phải cho phép lựa chọn hai phương pháp local planner để khảo sát nhưng vẫn giữ nguyên các thông số cơ khí và điều kiện môi trường.

Đề tài sử dụng hai môi trường thực hiện: MATLAB triển khai trực tiếp bộ lập đường và bộ điều khiển; ROS 2 Humble triển khai các thành phần dưới dạng hệ thống Node và plugin trong Navigation Stack Nav2. Các thành phần có đầu vào, đầu ra tương ứng nhưng không được mặc nhiên coi là cùng một thuật toán tối ưu hoặc cùng một bộ giải động lực học.

Cấu trúc ROS 2 lựa chọn gồm:
- Gazebo mô phỏng robot, địa hình phẳng, vật cản và cảm biến LiDAR hai chiều.
- Plugin mô phỏng lực dẫn động omni nhận các thành phần vận tốc đặt và phát odometry.
- Map Server cung cấp bản đồ chiếm chỗ cho lập đường toàn cục.
- Planner Server thực hiện thuật toán Navfn với lựa chọn A*.
- Controller Server chứa hai plugin: DWB và OmniTEB.
- Lifecycle Manager quản lý trạng thái các Node vòng đời.
- Chương trình goal client gửi yêu cầu ComputePathToPose và FollowPath.

**Vị trí Hình 3.1:** Sơ đồ cấu trúc ROS 2 gồm Gazebo–odom–/scan–costmap–Nav2 Planner Server–Controller Server–/cmd_vel–robot.

## 3.2. Mô hình điều khiển từ vận tốc đến mô-men bánh

Trong môi trường ROS 2, bộ lập quỹ đạo phát lệnh vận tốc thân dưới dạng Twist với ba thành phần $v_{x,\mathrm{ref}}$, $v_{y,\mathrm{ref}}$ và $\omega_{\mathrm{ref}}$. Tại mỗi chu kỳ, plugin xác định sai lệch vận tốc giữa tín hiệu đặt và phản hồi trạng thái.

Sử dụng bộ điều khiển gia tốc tham chiếu có giới hạn:

$$
\begin{aligned}
a_x^*&=\operatorname{sat}\{k_v(v_{x,\mathrm{ref}}-v_x)\},\\
a_y^*&=\operatorname{sat}\{k_v(v_{y,\mathrm{ref}}-v_y)\},\\
a_\omega^*&=\operatorname{sat}\{k_\omega(\omega_{\mathrm{ref}}-\omega_z)\}.
\end{aligned}
\tag{3.1}
$$

Trong mô hình thân rắn phẳng, lực tổng quát đặt được xác định từ các phương trình ở Chương 2:

$$
\begin{aligned}
F_x^*&=m(a_x^*-\omega_zv_y)+c_xv_x,\\
F_y^*&=m(a_y^*+\omega_zv_x)+c_yv_y,\\
M_z^*&=I_za_\omega^*+c_\omega\omega_z.
\end{aligned}
\tag{3.2}
$$

Từ lực tổng quát, mô-men bánh được phân phối bằng ma trận $\mathbf J$:

$$
\boldsymbol\tau^*=
\mathbf J(\mathbf J^T\mathbf J)^{-1}
\begin{bmatrix}F_x^*&F_y^*&M_z^*\end{bmatrix}^T.
\tag{3.3}
$$

Nếu một bánh vượt mô-men cực đại, bốn mô-men được giảm theo cùng một hệ số để không làm mất tỷ lệ điều khiển cơ bản. Với Gazebo, plugin quy đổi mô-men đã giới hạn thành lực tổng quát và tác động lên thân xe. Với MATLAB, mô-men giới hạn được đưa trở lại mô hình phương trình vi phân để tính gia tốc.

Hệ thống này cho phép bộ lập quỹ đạo làm việc trong không gian vận tốc, trong khi mô hình truyền động vẫn kiểm tra được giới hạn mô-men bánh xe. Cần lưu ý lực tổng quát không có nghĩa là đã mô phỏng đúng từng lực tiếp xúc con lăn; đây là giả thiết nghiên cứu được xác định ngay từ đầu.

## 3.3. Cấu trúc Navigation Stack trong ROS 2

Navigation Stack Nav2 được thiết kế theo kiến trúc modular, gồm các server cho lập đường, điều khiển, xử lý tác vụ và quản lý trạng thái. Bộ lập đường và bộ điều khiển được nạp thông qua pluginlib. Cách tổ chức này cho phép thay thế thuật toán mà không cần thay đổi kiến trúc xử lý bản đồ hoặc các Topic cơ bản.

Trong mô hình nghiên cứu, hai server quan trọng nhất là Planner Server và Controller Server. Planner Server nhận điểm đích, vị trí xuất phát và bản đồ chi phí toàn cục để tìm đường. Controller Server nhận đường đi, vị trí robot, vận tốc thực và local costmap để tính Twist điều khiển.

Dữ liệu odometry gồm tọa độ, góc hướng và vận tốc thân được cung cấp qua Topic /odom. LiDAR mô phỏng cung cấp thông tin khoảng cách theo hướng quét qua Topic /scan. Dữ liệu này được các lớp vật cản của costmap sử dụng để cập nhật các vùng không an toàn.

Để hệ thống hoạt động, các phép biến đổi tọa độ cần thống nhất. Cấu trúc TF sử dụng các hệ map, odom, base_link và laser_link. Trong bản mô phỏng, phép biến đổi map→odom được khai báo cố định vì trạng thái Gazebo được sử dụng làm tham chiếu vị trí; đây là giả thiết định vị lý tưởng, không phải thuật toán SLAM hay AMCL.

## 3.4. Cấu hình bộ lập đường toàn cục A*

Planner Server trong Nav2 có thể nạp plugin Navfn để tính đường từ vị trí hiện tại tới đích. Các tham số được khai báo trong tệp nav2_params.yaml theo cấu trúc Node và namespace plugin.

Ví dụ cấu hình chủ yếu:

    planner_server:
      ros__parameters:
        planner_plugins: ["GridBased"]
        GridBased:
          plugin: "nav2_navfn_planner/NavfnPlanner"
          use_astar: true
          tolerance: 0.30
          allow_unknown: false

Tham số use_astar bật lựa chọn mở rộng nút theo A*; tolerance cho phép sai số vị trí đích trong phạm vi nhỏ; allow_unknown=false tránh lựa chọn vùng chưa biết trên bản đồ toàn cục.

Kết quả là đường đi kiểu nav_msgs/Path trong hệ tọa độ map. Đường này được truyền tới Controller Server bằng yêu cầu FollowPath. Bản đồ global costmap sử dụng static layer từ tệp bản đồ và obstacle layer cập nhật từ dữ liệu LiDAR.

## 3.5. Cấu hình local planner DWB trong Nav2

### 3.5.1. Khai báo plugin

DWB là bộ điều khiển mặc định thuộc họ Dynamic Window Approach được Nav2 hỗ trợ trong ROS 2 Humble. Plugin được khai báo dưới tên DWB:

    controller_server:
      ros__parameters:
        controller_plugins: ["DWB", "OmniTEB"]
        DWB:
          plugin: "dwb_core::DWBLocalPlanner"

Việc sử dụng mảng controller_plugins cho phép Controller Server nạp cả hai plugin và lựa chọn bằng trường controller_id khi thực hiện tác vụ FollowPath. Cấu hình trên không làm thay đổi cơ cấu điều khiển hoặc trạng thái của robot.

### 3.5.2. Giới hạn vận tốc và gia tốc

Đối với robot omni, tham số cần kiểm tra đầu tiên là giới hạn vận tốc ngang. Nếu đặt max_vel_y=0 và min_vel_y=0, DWB sẽ hành xử như một robot không cho phép chuyển động ngang, làm mất tính chất toàn hướng của mô hình.

Các giới hạn được chọn trong cấu hình nghiên cứu:

| Tham số DWB | Giá trị | Vai trò |
|---|---:|---|
| min_vel_x / max_vel_x | -0,65 / 0,65 m/s | Vận tốc tiến và lùi |
| min_vel_y / max_vel_y | -0,65 / 0,65 m/s | Vận tốc ngang hai chiều |
| max_vel_theta | 1,20 rad/s | Vận tốc quay lớn nhất |
| max_speed_xy | 0,85 m/s | Giới hạn tốc độ tổng hợp XY |
| acc_lim_x / acc_lim_y | 0,85 m/s² | Giới hạn gia tốc |
| acc_lim_theta | 1,40 rad/s² | Gia tốc góc |
| controller_frequency | 10 Hz | Chu kỳ tính lệnh |

Ngoài các giá trị trên, cần khai báo các tham số decel_lim tương ứng với gia tốc hãm; và min_x_velocity_threshold, min_y_velocity_threshold để tránh bỏ qua tín hiệu vận tốc nhỏ.

### 3.5.3. Lấy mẫu và dự đoán

Các tham số quan trọng:

    vx_samples: 11
    vy_samples: 11
    vtheta_samples: 15
    sim_time: 1.2
    linear_granularity: 0.05
    angular_granularity: 0.035

DWB lấy mẫu ba thành phần vận tốc trong cửa sổ động và mô phỏng các chuyển động để chấm điểm. Các giá trị trên cho thấy hệ có khả năng xét chuyển động ngang thông qua 11 mức mẫu vy. Số tổ hợp lý thuyết là tích ba số mẫu; tuy nhiên số lần đánh giá thực có thể giảm do loại sớm những quỹ đạo vi phạm ràng buộc.

Tăng số mẫu giúp tìm kiếm mịn hơn nhưng làm tăng chi phí tính toán; tăng thời gian mô phỏng giúp xét xa hơn nhưng có thể làm sai số dự đoán lớn hơn. Khi điều chỉnh, nên thay đổi từng nhóm tham số và đo thời gian tính toán thực trên máy.

### 3.5.4. Các bộ đánh giá quỹ đạo

DWB sử dụng hệ thống critics để chấm điểm các ứng viên. Trong mô hình nghiên cứu, các critic gồm Oscillation, BaseObstacle, GoalAlign, PathAlign, PathDist và GoalDist.

BaseObstacle đánh giá nguy cơ va chạm hoặc đi gần vật cản; PathAlign và PathDist có xu hướng giữ robot đi theo đường toàn cục; GoalAlign và GoalDist khuyến khích tiến tới mục tiêu; Oscillation hạn chế các hành vi đổi lệnh qua lại.

Các hệ số scale quy định tầm quan trọng tương đối của từng yếu tố. Việc tăng hệ số tránh vật cản quá cao có thể khiến robot khó tiến trong đường hẹp, còn tăng hệ số bám tuyến có thể làm robot chậm thích nghi với vật cản mới. Các thông số này nên được lựa chọn từ các thử nghiệm lặp lại thay vì dựa trên một lần mô phỏng.

**Vị trí Hình 3.2:** Các trường dữ liệu DWB, quá trình lấy mẫu trong không gian vx–vy–wz và tập critics đánh giá quỹ đạo.

## 3.6. Cấu hình local planner OmniTEB

### 3.6.1. Phương pháp xây dựng plugin

Trong ROS 2 Humble, TEB không được cài mặc định như DWB. Để xây dựng hệ thống có thể chuyển thuật toán trong cùng Navigation Stack, đề tài tạo plugin nghiên cứu OmniTEB sử dụng giao diện nav2_core::Controller và đăng ký với pluginlib.

Plugin cung cấp các phương thức configure, activate, deactivate, cleanup, setPlan, computeVelocityCommands và setSpeedLimit theo API Nav2 Humble. Mỗi khi nhận đường toàn cục, nó lưu đường và tại chu kỳ tính lệnh sẽ chọn đoạn đường phía trước robot làm quỹ đạo khởi tạo.

Tên loại plugin được đăng ký là omni4_nav/OmniTebController; tên ID trong Controller Server là OmniTEB.

### 3.6.2. Biểu diễn và tối ưu quỹ đạo

Quỹ đạo cục bộ sử dụng bảy điểm XY và sáu khoảng thời gian giữa các điểm. Hai đầu đoạn giữ theo vị trí hiện tại và đoạn mục tiêu cục bộ; các điểm giữa có thể di chuyển. Mỗi khoảng thời gian phải dương.

Một hàm mục tiêu tiêu biểu bao gồm tổng thời gian, độ mượt, sai lệch với tuyến A*, chi phí vật cản và điều kiện vận tốc, gia tốc. Với các điểm $P_i$ và thời gian $\Delta t_i$, chi phí có dạng

$$
J=\lambda_t\sum_i\Delta t_i+
\lambda_s\sum_i\lVert P_{i+1}-2P_i+P_{i-1}\rVert^2+
\lambda_pJ_{\rm path}+
\lambda_oJ_{\rm obs}+
\lambda_vJ_{\rm speed}+
\lambda_aJ_{\rm accel}.
\tag{3.4}
$$

Plugin thực hiện tìm kiếm không dùng đạo hàm theo tọa độ và thời gian với số lần lặp hữu hạn. Sau tối ưu, đường được lấy mẫu dọc từng đoạn và kiểm tra bằng local costmap; phương án không an toàn sẽ bị từ chối.

Điểm cần lưu ý là phiên bản này không sử dụng bộ giải đồ thị g2o, không xét nhiều lớp đồng luân và không chứa toàn bộ ràng buộc phi tuyến của bộ TEB chính thức. Do đó trong thuyết minh, các kết quả cần gọi là **OmniTEB rút gọn** hoặc **TEB-inspired controller**, không được mô tả như kết quả từ teb_local_planner chính thức.

### 3.6.3. Các tham số cấu hình

Ví dụ khai báo trong nav2_params.yaml:

    OmniTEB:
      plugin: "omni4_nav/OmniTebController"
      max_vx: 0.65
      max_vy: 0.65
      max_w: 1.2
      max_accel: 0.85
      lookahead: 2.4
      footprint_radius: 0.31
      goal_xy_tolerance: 0.24
      minimum_time_gap: 0.14
      controller_dt: 0.10

Tương tự DWB, plugin OmniTEB hỗ trợ lệnh vận tốc ngang. Tuy nhiên, tập tham số và cách chọn quỹ đạo khác DWB, vì vậy khi đánh giá cần ghi rõ bộ điều khiển và giá trị cấu hình được sử dụng.

### 3.6.4. Chuyển quỹ đạo thành lệnh điều khiển

Sau tối ưu, vận tốc tham chiếu theo hệ thế giới được tính từ điểm đầu tới điểm kế tiếp và thời gian giữa chúng. Vận tốc được chuyển về hệ thân:

$$
\begin{bmatrix}
v_x\\v_y
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta&\sin\theta\\
-\sin\theta&\cos\theta
\end{bmatrix}
\frac{P_1-P_0}{\Delta t_0}.
\tag{3.5}
$$

Vận tốc góc được xác định từ sai lệch hướng và giới hạn theo khả năng quay của robot. Sau đó, ba thành phần được đưa vào Twist và gửi tới bộ điều khiển lực tương đương của mô hình Gazebo.

**Vị trí Hình 3.3:** Lưu đồ OmniTEB: nhận đường A* → tạo 7 nút → tối ưu XY và thời gian → kiểm tra costmap → phát vx/vy/wz.

## 3.7. Cấu hình bản đồ chi phí và cảm biến

Global costmap dùng static layer từ tệp bản đồ, kết hợp dữ liệu vật cản mới được phát hiện qua LiDAR. Local costmap sử dụng cửa sổ dịch chuyển theo robot và cập nhật vật cản theo Topic /scan. Inflation layer nới rộng vùng nguy hiểm theo bán kính robot, giúp bộ điều khiển sử dụng điểm tham chiếu ở tâm robot nhưng vẫn hạn chế va chạm.

Trong mô hình, bán kính xấp xỉ robot là 0,32 m, local costmap rộng 5 m và có độ phân giải 0,05 m. Việc lựa chọn kích thước costmap phải đủ lớn so với khoảng nhìn trước của controller và phạm vi quét của cảm biến. Nếu vùng local costmap quá nhỏ, bộ điều khiển có thể không quan sát đủ đoạn đường để đưa ra quỹ đạo ổn định.

Các phép biến đổi map→odom, odom→base_link, base_link→laser_link được thiết lập để Nav2 có thể chuyển tọa độ giữa các nguồn dữ liệu. Nếu sai hệ tọa độ, sai hướng trục hoặc không đồng bộ thời gian, robot có thể nhận lệnh điều khiển không phù hợp dù thuật toán lập quỹ đạo chính xác.

## 3.8. Trình tự triển khai và vận hành chương trình

Hệ thống được thực hiện theo các bước: xây dựng gói ROS 2, mô tả robot bằng SDF, biên dịch plugin C++, tạo bản đồ chiếm chỗ, khởi chạy Gazebo, khởi động Map Server/Planner Server/Controller Server và chờ Lifecycle Manager đưa các server sang trạng thái hoạt động.

Sau đó, công cụ send_goal.py gửi action ComputePathToPose để lấy đường A*, rồi gửi action FollowPath kèm controller_id DWB hoặc OmniTEB. Khi thực hiện từng thử nghiệm, chương trình cần ghi lại thời gian, trạng thái robot và các tín hiệu điều khiển để có thể đánh giá theo cùng bộ tiêu chí.

Các lệnh chạy, thông số cấu hình và phương án xử lý lỗi được trình bày tại tài liệu docs/RUN_ROS2.md của dự án. Chương trình giữ nguyên các thư mục Ackermann cũ; do đó dữ liệu ROS 2 của mô hình mới không được ghi đè dữ liệu mô phỏng trước đây.

## Kết luận chương 3

Chương 3 đã xây dựng cấu trúc điều khiển ba thành phần vận tốc và cơ chế chuyển lực tổng quát thành mô-men cho bốn bánh omni. Trên ROS 2 Humble, hệ thống dẫn đường được tổ chức bằng các server của Nav2, trong đó A* được cấu hình trong Planner Server, còn DWB và OmniTEB được khai báo như hai plugin trong Controller Server. Các tham số vận tốc ngang, số mẫu, thời gian dự đoán, hàm đánh giá và các kiểm tra an toàn là thành phần quan trọng quyết định khả năng khai thác chuyển động toàn hướng của robot.
