# CHƯƠNG 4. MÔ PHỎNG VÀ ĐÁNH GIÁ KẾT QUẢ

## 4.1. Mục đích và nguyên tắc thực nghiệm

Mục tiêu của chương là trình bày quá trình mô phỏng robot omni bốn bánh và các phương pháp đánh giá hoạt động của hệ thống dẫn đường. Những kết quả định lượng được đưa ra phải có dữ liệu thực tế từ các lần mô phỏng; không sử dụng số liệu giả định như kết quả đã đo.

Trong nghiên cứu, hai môi trường triển khai gồm MATLAB và ROS 2/Gazebo. MATLAB tạo điều kiện khảo sát trực tiếp hệ phương trình trạng thái và mô-men từng bánh. ROS 2/Gazebo cho phép quan sát hình học ba chiều và kiểm tra cơ chế tích hợp của các bộ định tuyến Nav2. Cả hai dùng cùng cấu hình robot X-drive nhưng khác phương pháp tính toán, mô hình tiếp xúc và hiện thực local planner, nên không được mặc nhiên xem kết quả số là hoàn toàn tương đương.

Để so sánh có ý nghĩa, cần sử dụng thống nhất trạng thái ban đầu, vị trí đích, vị trí/kích thước vật cản, phạm vi bản đồ và giới hạn vận tốc. Trong từng thử nghiệm, chỉ nên thay đổi bộ lập quỹ đạo DWA/DWB hoặc TEB rút gọn, giữ các tham số còn lại không đổi.

## 4.2. Môi trường mô phỏng MATLAB

### 4.2.1. Xây dựng chương trình

Chương trình MATLAB được tổ chức thành các mô-đun trong thư mục matlab/+omni4. Mô-đun params khai báo các tham số robot, giới hạn vận tốc, mô-men bánh và hình học môi trường. Mô-đun jacobian xây dựng ma trận chuyển đổi động học, rhs tính đạo hàm sáu trạng thái và rk4 thực hiện tích phân Runge–Kutta bậc bốn.

Thuật toán A* được thực hiện bởi astar, có chức năng kiểm tra ô chiếm chỗ và tìm tuyến trên lưới. Thuật toán DWA được thực hiện bởi dwa, lấy mẫu vận tốc dọc, ngang và vận tốc góc; thuật toán TEB rút gọn được thực hiện bởi teb, tối ưu tọa độ và thời gian của dải quỹ đạo.

Chương trình run_demo thực hiện hai lần mô phỏng với cùng điều kiện ban đầu, lần lượt sử dụng DWA và TEB rút gọn. Sau mỗi lần chạy, chương trình tạo bảng CSV chứa trạng thái và mô-men các bánh, đồng thời lưu đồ thị quỹ đạo và các đại lượng điều khiển.

### 4.2.2. Các thông số mô phỏng

Mô hình sử dụng khối lượng 18 kg, bán kính bánh 0,075 m, giới hạn mô-men mỗi bánh 1,8 Nm, giới hạn vận tốc dọc/ngang 0,85 m/s và vận tốc góc 1,2 rad/s. Bước tích phân động lực học là 0,04 s, chu kỳ cập nhật local planner là 0,20 s.

Bản đồ mặc định là khu vực hình vuông có tọa độ từ -5 m đến 5 m theo cả hai phương. Vị trí xuất phát gần (-4,0; -3,3) m, mục tiêu (4,0; 3,4) m. Ba vật cản hình tròn được khai báo tại các vị trí và bán kính:

| Vật cản | Tọa độ X (m) | Tọa độ Y (m) | Bán kính (m) |
|---|---:|---:|---:|
| 1 | -1,0 | 0,4 | 0,66 |
| 2 | 0,7 | -0,8 | 0,68 |
| 3 | 1,6 | 1,5 | 0,64 |

Để bảo đảm an toàn, vùng cấm của mỗi vật cản được nới thêm bán kính thân robot và khoảng dự trữ. Khi quỹ đạo dự đoán đi vào vùng cấm, local planner loại phương án điều khiển tương ứng.

**Vị trí Hình 4.1:** Bản đồ MATLAB gồm ba vật cản, điểm xuất phát, điểm đích và tuyến A*.

### 4.2.3. Dữ liệu xuất mô phỏng

Đầu ra sau mỗi lần chạy gồm thời gian, tọa độ XY, yaw, vận tốc dọc, vận tốc ngang, vận tốc góc, ba thành phần lệnh tham chiếu và bốn mô-men bánh. Các dữ liệu được lưu thành hai tệp CSV để thuận lợi trong phân tích bằng MATLAB, Python hoặc các công cụ khác.

Thông tin mô-men ở đây là mô-men điều khiển từ mô hình bánh ảo, không phải giá trị đo từ động cơ thực. Tốc độ lăn bánh có thể tính từ ma trận Jacobi và trạng thái vận tốc thân.

## 4.3. Môi trường mô phỏng ROS 2/Gazebo

### 4.3.1. Mô hình robot và thế giới

Mô hình robot được mô tả bằng tệp SDF, gồm thân xe, bốn bánh và khớp quay. Plugin mô phỏng chuyển động toàn hướng được xây dựng bằng C++ và nạp vào Gazebo Classic 11. Phần mềm nhận tín hiệu vận tốc từ Topic /cmd_vel và phát trạng thái vị trí/vận tốc về /odom.

Thế giới Gazebo mặc định gồm sàn phẳng và ba vật cản tương ứng với bản đồ dùng trong MATLAB. LiDAR hai chiều mô phỏng được đặt trên thân xe và xuất các phép đo khoảng cách qua /scan, phục vụ cập nhật local costmap.

Một thế giới dốc được tạo thêm để khảo sát sơ bộ khả năng chuyển động của mô hình khi bề mặt thay đổi cao độ. Tuy nhiên, đây chỉ là kịch bản bổ sung. Mô hình con lăn chi tiết và bản đồ độ dốc cho Nav2 chưa được hiệu chỉnh, nên dữ liệu dốc không được dùng để kết luận định lượng về lực bám thật của bánh omni.

**Vị trí Hình 4.2:** Mô hình robot omni X-drive trong Gazebo và vị trí các vật cản tại thế giới phẳng.

### 4.3.2. Tích hợp Navigation Stack

Nav2 Planner Server tạo đường đi toàn cục bằng A*. Controller Server chứa hai plugin DWB và OmniTEB. Người dùng chọn thuật toán thông qua tên controller_id khi gửi action FollowPath. Đầu ra của Controller Server là lệnh Twist đầy đủ ba thành phần vận tốc.

Bộ điều khiển dẫn động biến lệnh vận tốc thành lực tổng quát và mô-men bánh, cập nhật chuyển động trong Gazebo và phát odometry để khép kín vòng điều khiển. Các dữ liệu /odom, /cmd_vel, /scan và /omni4/wheel_state cần được ghi lại khi thực hiện thí nghiệm.

### 4.3.3. Những điều kiện triển khai

Trước khi chạy, cần kiểm tra phiên bản ROS 2 Humble, Gazebo Classic 11, pluginlib của Nav2, các thư viện C++ đã biên dịch và cấu hình đường dẫn plugin. Khi hệ thống khởi động, Map Server, Planner Server và Controller Server phải được chuyển sang trạng thái active.

Ngoài ra cần kiểm tra cây TF map–odom–base_link–laser_link, tránh các lỗi thời gian mô phỏng hoặc sai hướng vận tốc. Đặc biệt, vận tốc theo trục y của Twist phải được chuyển tới plugin lực và không được mặc định bằng không như trong nhiều cấu hình robot vi sai.

## 4.4. Xây dựng các kịch bản thử nghiệm

Các kịch bản được tổ chức từ đơn giản đến phức tạp nhằm kiểm tra riêng mô hình động học và khả năng dẫn đường.

**Thử nghiệm 1: Chuyển động thẳng.** Cấp vận tốc tham chiếu $v_x=0,4$ m/s, $v_y=0$, $\omega_z=0$. Kết quả mong đợi là robot chuyển động dọc trục thân; bốn bánh có tốc độ quy đổi cùng dấu. Dữ liệu cần ghi gồm sai lệch tọa độ, vận tốc thân và tốc độ các bánh.

**Thử nghiệm 2: Chuyển động ngang.** Cấp $v_x=0$, $v_y=0,4$ m/s, $\omega_z=0$. Mô hình đúng phải tạo ra dịch chuyển ngang mà yaw gần như không thay đổi. Đây là bài thử quan trọng để chứng minh tính toàn hướng và phát hiện cấu hình nhầm thành robot vi sai hoặc Ackermann.

**Thử nghiệm 3: Quay tại chỗ.** Cấp $v_x=v_y=0$, $\omega_z=0,5$ rad/s. Cần kiểm tra vị trí tâm robot không dịch chuyển đáng kể và dấu vận tốc bánh phù hợp phương trình động học nghịch.

**Thử nghiệm 4: Dẫn đường bằng DWA/DWB.** Giữ nguyên bản đồ vật cản, chạy từ trạng thái ban đầu đến đích bằng local planner sử dụng cửa sổ động, ghi lại quỹ đạo, vận tốc và thời gian.

**Thử nghiệm 5: Dẫn đường bằng TEB rút gọn.** Giữ nguyên điều kiện thử nghiệm 4, chỉ thay local planner; ghi lại các chỉ tiêu tương ứng.

**Thử nghiệm 6: Khảo sát giới hạn mô hình trên dốc (tùy chọn).** Sử dụng mô hình địa hình bổ sung để quan sát sự biến thiên vận tốc và lực điều khiển. Kết quả được ghi rõ là khảo sát sơ bộ, không dùng làm chứng minh đặc tính bám của bánh omni thực.

## 4.5. Các chỉ tiêu đánh giá kết quả

### 4.5.1. Sai lệch cuối quỹ đạo

Với vị trí mục tiêu $(x_g,y_g)$ và vị trí robot cuối thí nghiệm $(x_f,y_f)$:

$$
e_f=\sqrt{(x_f-x_g)^2+(y_f-y_g)^2}.
\tag{4.1}
$$

Chỉ tiêu này cho biết khả năng đến gần mục tiêu. Cần kết hợp với sai lệch góc cuối và trạng thái hoàn thành action FollowPath để đánh giá đúng yêu cầu nhiệm vụ.

### 4.5.2. Chiều dài quỹ đạo thực tế

Với dữ liệu vị trí lấy mẫu $(x_k,y_k)$:

$$
L_{\rm path}=\sum_{k=1}^{N-1}
\sqrt{(x_{k+1}-x_k)^2+(y_{k+1}-y_k)^2}.
\tag{4.2}
$$

Chiều dài quỹ đạo có thể dùng để đánh giá mức độ vòng tránh vật cản so với tuyến toàn cục. Tuy nhiên, đường ngắn chưa chắc an toàn hoặc dễ thực hiện hơn nếu độ cong hoặc gia tốc thay đổi đột ngột.

### 4.5.3. Sai lệch bám tuyến

Gọi $d_k$ là khoảng cách từ vị trí robot tới tuyến A* ở mẫu thứ $k$. Sai số căn phương trung bình:

$$
\mathrm{RMSE}=
\sqrt{\frac{1}{N}\sum_{k=1}^{N}d_k^2}.
\tag{4.3}
$$

Phương pháp này cho phép đánh giá mức độ bám tuyến và sự sai khác khi bộ lập quỹ đạo phải tránh vật cản mới phát hiện.

### 4.5.4. Độ mượt lệnh điều khiển

Với vector vận tốc lệnh $\mathbf u_k=[v_{x,k},v_{y,k},\omega_k]^T$, một chỉ tiêu độ mượt rời rạc là

$$
J_{\Delta u}=\frac{1}{N-1}
\sum_{k=1}^{N-1}\lVert\mathbf u_{k+1}-\mathbf u_k\rVert^2.
\tag{4.4}
$$

Khi sử dụng chỉ tiêu này cần chuẩn hóa đơn vị hoặc tách riêng thành phần vận tốc thẳng và vận tốc góc, bởi các đại lượng có đơn vị khác nhau. Ngoài ra có thể tính gia tốc xấp xỉ bằng sai phân chia cho chu kỳ lấy mẫu.

### 4.5.5. Khoảng cách an toàn và tỷ lệ hoàn thành

Khoảng cách nhỏ nhất tới các vật cản được ký hiệu $d_{\min}$ và được xác định từ dữ liệu vị trí, kích thước robot và hình học vật cản. Mỗi lần robot xâm phạm vùng có va chạm hoặc kết thúc action ở trạng thái thất bại cần được ghi riêng.

Tỷ lệ hoàn thành được tính theo:

$$
S=\frac{N_{\rm completed}}{N_{\rm trials}}\times100\%.
\tag{4.5}
$$

Để tránh kết luận chỉ dựa vào một lần chạy, mỗi kịch bản nên được lặp lại với trạng thái khởi tạo và cấu hình được kiểm soát; trường hợp thêm nhiễu hoặc thay đổi vật cản cần được ghi rõ trong nhật ký thử nghiệm.

## 4.6. Tổ chức bảng kết quả và đồ thị

Để điền kết quả thực tế, có thể sử dụng bảng tổng hợp sau sau khi chạy đủ số thí nghiệm.

| Bộ điều khiển | Hoàn thành/ số lần chạy | Thời gian (s) | Đường đi (m) | RMSE (m) | Khoảng cách nhỏ nhất (m) |
|---|---|---|---|---|---|
| MATLAB DWA | Chờ dữ liệu | — | — | — | — |
| MATLAB TEB rút gọn | Chờ dữ liệu | — | — | — | — |
| ROS 2 Nav2 DWB | Chờ dữ liệu | — | — | — | — |
| ROS 2 OmniTEB | Chờ dữ liệu | — | — | — | — |

Trong các đồ thị, nên thể hiện đồng thời đường A*, quỹ đạo thực của robot, vị trí vật cản và các điểm dừng. Các đồ thị thời gian cần thể hiện riêng $v_x$, $v_y$, $\omega_z$ và ba lệnh vận tốc tham chiếu. Đối với nghiên cứu động lực học, có thể bổ sung đồ thị mô-men bốn bánh và lực tổng quát được tính bởi mô hình.

**Vị trí Hình 4.3:** Đồ thị đường A* và quỹ đạo DWA/TEB trên cùng bản đồ MATLAB.

**Vị trí Hình 4.4:** Đồ thị vận tốc dọc, vận tốc ngang, vận tốc góc và mô-men bốn bánh.

**Vị trí Hình 4.5:** Màn hình Gazebo / Nav2, bao gồm robot, vật cản, tuyến toàn cục và local costmap.

Các vị trí hình và bảng được giữ dưới dạng mẫu chưa điền kết quả. Sau khi có file CSV và log chạy Gazebo, có thể tự động tạo đồ thị và chèn vào báo cáo. Không được trình bày những giá trị giả định như kết quả đã kiểm chứng.

## 4.7. Thảo luận về sự khác biệt mô hình

Về lý thuyết, MATLAB và ROS 2 sử dụng cùng ma trận động học X-drive, nhưng phương pháp tích phân và giả thiết tiếp xúc không hoàn toàn giống nhau. MATLAB tích phân phương trình thân cứng trực tiếp bằng RK4 và mô hình mô-men bánh giới hạn. Gazebo giải chuyển động nhiều vật rắn bằng bộ giải vật lý, đồng thời plugin áp lực tổng quát tương đương để thay cho chi tiết con lăn omni.

Về thuật toán, DWA trong MATLAB là phiên bản lấy mẫu trực tiếp được viết cho robot nghiên cứu. DWB trong Nav2 là plugin có kiến trúc critic và cơ chế tích hợp costmap riêng. Tương tự, TEB MATLAB được tối ưu bằng fminsearch; plugin OmniTEB trên Nav2 là bộ tối ưu đơn giản trong C++, không phải bản đầy đủ của TEB chuẩn.

Vì vậy, khi đánh giá cần phân biệt hai mục tiêu: kiểm tra tính đúng đắn mô hình và đánh giá khả năng dẫn đường. Kết quả mô phỏng không thể sử dụng để kết luận trực tiếp về robot thực nếu chưa kiểm chứng cảm biến, ma sát và hệ truyền động.

## Kết luận chương 4

Chương 4 đã trình bày cấu trúc mô phỏng MATLAB và ROS 2/Gazebo, xây dựng các kịch bản kiểm tra chuyển động toàn hướng và phương pháp đánh giá các thuật toán lập quỹ đạo. Các chỉ tiêu gồm sai lệch đích, chiều dài quỹ đạo, RMSE bám tuyến, độ mượt điều khiển, khoảng cách an toàn và tỷ lệ hoàn thành. Việc đánh giá định lượng sẽ được hoàn thiện trên cơ sở dữ liệu CSV, odometry và log action thu được từ các lần chạy mô phỏng thực tế.
