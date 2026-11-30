# CHƯƠNG 1. TỔNG QUAN VỀ HỆ THỐNG DẪN ĐƯỜNG CHO ROBOT DI ĐỘNG

## 1.1. Khái niệm về hệ thống dẫn đường

Hệ thống dẫn đường có nhiệm vụ xác định và thực hiện chuyển động của robot từ trạng thái ban đầu tới trạng thái mục tiêu trong môi trường làm việc. Một hệ thống dẫn đường tự động thường được tổ chức thành các thành phần: xác định trạng thái, bản đồ môi trường, lập đường đi toàn cục, lập quỹ đạo cục bộ và điều khiển các cơ cấu chấp hành. Thông tin trạng thái thường bao gồm tọa độ, hướng thân và vận tốc; thông tin môi trường bao gồm vị trí vật cản, những vùng không thể đi qua và các giới hạn làm việc.

Bộ lập đường toàn cục sử dụng dữ liệu bản đồ để xác định một tuyến nối vị trí xuất phát đến mục tiêu. Bộ lập quỹ đạo cục bộ nhận tuyến này làm tham chiếu, đồng thời xét trạng thái hiện tại, vật cản mới được phát hiện và giới hạn chuyển động để tạo lệnh điều khiển trong thời gian ngắn. Trạng thái thực tế sau mỗi chu kỳ được phản hồi về bộ điều khiển, hình thành cấu trúc vòng kín.

Đối với robot omni bốn bánh, đầu ra điều khiển có ba đại lượng độc lập gồm vận tốc dọc theo thân, vận tốc ngang theo thân và vận tốc góc quay quanh trục thẳng đứng. Đây là điểm khác biệt căn bản so với robot vi sai hoặc robot Ackermann. Bộ lập quỹ đạo không chỉ lựa chọn hướng chạy mà còn có thể chủ động ra lệnh di chuyển ngang để tránh chướng ngại vật hoặc điều chỉnh vị trí cuối cùng.

**Vị trí Hình 1.1:** Sơ đồ hệ thống dẫn đường: cảm nhận trạng thái → bản đồ → A* toàn cục → local planner → điều khiển bánh omni → phản hồi.

## 1.2. Phân biệt đường đi và quỹ đạo chuyển động

Đường đi, hay path, là tập hợp các vị trí hình học mô tả tuyến di chuyển. Nó chưa nhất thiết xác định thời điểm robot đạt tới từng điểm. Quỹ đạo, hay trajectory, chứa thêm thông tin thời gian, hướng, vận tốc và có thể cả gia tốc. Trong hệ thống tự hành, một đường đi hợp lệ về mặt hình học chưa chắc thực hiện được nếu yêu cầu vận tốc hoặc gia tốc vượt khả năng của robot.

Gọi đường đi toàn cục là tập các điểm

$$
\mathcal P=\{P_0,P_1,\ldots,P_n\},\qquad P_i=(x_i,y_i).
\tag{1.1}
$$

Quỹ đạo chuyển động có thể biểu diễn thông qua vector trạng thái theo thời gian

$$
\mathbf q(t)=
\begin{bmatrix}x(t)&y(t)&\theta(t)\end{bmatrix}^{T},
\qquad t\in[0,T].
\tag{1.2}
$$

Đối với robot omni, vectơ vận tốc điều khiển trong hệ thân là

$$
\mathbf u_b=
\begin{bmatrix}
v_x & v_y & \omega_z
\end{bmatrix}^{T}.
\tag{1.3}
$$

Trong đó $v_x$ và $v_y$ lần lượt là vận tốc dọc, vận tốc ngang; $\omega_z$ là vận tốc góc quay thân. Do có ba thành phần điều khiển, robot có thể đổi vị trí mà không nhất thiết đổi góc hướng thân.

## 1.3. Thuật toán lập đường toàn cục

Lập đường toàn cục là quá trình lựa chọn tuyến đi từ điểm xuất phát tới mục tiêu dựa trên bản đồ đã biết. Hai nhóm phương pháp phổ biến là tìm kiếm trên đồ thị và lấy mẫu trong không gian cấu hình. Dijkstra giải bài toán chi phí nhỏ nhất trên đồ thị trọng số không âm; A* bổ sung hàm ước lượng chi phí từ nút hiện tại đến đích; RRT xây dựng cây tìm kiếm bằng lấy mẫu ngẫu nhiên và RRT* bổ sung cơ chế cải thiện chất lượng nghiệm.

Trong chuyên đề này, thuật toán A* được lựa chọn làm bộ lập đường toàn cục vì thuận tiện với bản đồ lưới hai chiều, dễ kiểm tra vùng có vật cản và tương thích với cách tổ chức Nav2. Hàm đánh giá được biểu diễn:

$$
f(n)=g(n)+h(n).
\tag{1.4}
$$

Trong đó $g(n)$ là chi phí thực tế từ điểm xuất phát đến nút đang xét; $h(n)$ là chi phí ước lượng đến mục tiêu. Với bản đồ lưới, chi phí mỗi bước có thể lấy bằng chiều dài dịch chuyển giữa hai nút, còn $h$ lấy bằng khoảng cách Euclid.

Trong MATLAB, thuật toán được triển khai trên lưới tám hướng, loại các ô bị vật cản chiếm chỗ sau khi mở rộng theo bán kính robot. Trong ROS 2, Nav2 sử dụng plugin Navfn với tùy chọn A* trong Planner Server. Đường tìm được được chuyển cho bộ lập quỹ đạo cục bộ để thực hiện.

Một yêu cầu quan trọng là bản đồ sử dụng cho MATLAB và bản đồ mô phỏng Gazebo phải có cùng tọa độ, kích thước và vị trí vật cản khi cần đánh giá kết quả giữa hai môi trường. Các kịch bản chạy trong chuyên đề vì vậy dùng chung một tập tham số cơ bản.

## 1.4. Tổng quan về lập quỹ đạo cục bộ

Bộ lập quỹ đạo cục bộ lựa chọn chuyển động trong một khoảng thời gian dự đoán hữu hạn. Tại mỗi chu kỳ, bộ điều khiển lấy trạng thái hiện tại, một đoạn đường toàn cục phía trước và thông tin vật cản trong phạm vi quan sát. Sau đó, một tập chuyển động hoặc một quỹ đạo được tạo ra, kiểm tra tính an toàn và chuyển thành tín hiệu vận tốc.

Các yêu cầu đối với thuật toán bao gồm: không xâm phạm vùng vật cản; tuân thủ giới hạn vận tốc và gia tốc; tiến tới mục tiêu; hạn chế dao động điều khiển; đáp ứng đủ nhanh trong chu kỳ tính toán. Với robot omni, thuật toán phải tận dụng được khả năng tạo vận tốc ngang khác không, đồng thời không giả thiết cơ cấu lái Ackermann.

Các phương pháp tiêu biểu gồm trường thế nhân tạo APF, Dynamic Window Approach (DWA), Timed Elastic Band (TEB) và Model Predictive Control (MPC). APF có cấu trúc đơn giản nhưng dễ mắc cực tiểu cục bộ. MPC có khả năng đưa mô hình động lực học và ràng buộc vào tối ưu nhưng yêu cầu tính toán cao hơn. DWA và TEB được lựa chọn phân tích sâu trong chuyên đề vì chúng đại diện cho hai cách tiếp cận khác nhau: lấy mẫu lệnh điều khiển và tối ưu trực tiếp chuỗi trạng thái theo thời gian.

## 1.5. Phương pháp cửa sổ động DWA

### 1.5.1. Nguyên lý

DWA là phương pháp tránh vật cản trong không gian vận tốc, phát triển trên cơ sở xét các lệnh vận tốc robot có thể đạt được trong một chu kỳ từ trạng thái hiện tại. Thay vì chỉ lựa chọn hướng tới đích, thuật toán lấy mẫu các cặp hoặc bộ vận tốc khả thi, dự đoán chuyển động và đánh giá từng quỹ đạo bằng hàm chi phí.

Đối với robot omni, không gian điều khiển được mở rộng thành ba chiều:

$$
\mathbf u=(v_x,v_y,\omega_z)^T.
\tag{1.5}
$$

Nếu vận tốc hiện tại là $\mathbf u_k$, chu kỳ điều khiển là $\Delta t_c$, giới hạn gia tốc dọc, ngang và góc là $a_x,a_y,a_\omega$, cửa sổ động được xác định:

$$
\begin{aligned}
v_x&\in[v_{x,k}-a_x\Delta t_c,\ v_{x,k}+a_x\Delta t_c],\\
v_y&\in[v_{y,k}-a_y\Delta t_c,\ v_{y,k}+a_y\Delta t_c],\\
\omega_z&\in[\omega_k-a_\omega\Delta t_c,\ \omega_k+a_\omega\Delta t_c].
\end{aligned}
\tag{1.6}
$$

Các khoảng tiếp tục được giới hạn bởi vận tốc tối đa theo từng trục. Việc lấy mẫu cả $v_y$ giúp robot lựa chọn chuyển động ngang thay vì bắt buộc phải quay thân rồi mới di chuyển.

### 1.5.2. Dự đoán và kiểm tra an toàn

Với mỗi ứng viên điều khiển, mô hình chuyển động được tích phân trong khoảng dự đoán $T_p$. Quỹ đạo dự đoán gồm các trạng thái $X_0,X_1,\ldots,X_N$. Tại từng trạng thái, thuật toán kiểm tra khoảng cách từ biên robot tới vật cản; nếu khoảng cách không bảo đảm an toàn thì ứng viên bị loại bỏ.

Trong mô hình thực hiện bằng MATLAB, quỹ đạo được tích phân từ mô hình động lực học phẳng có giới hạn mô-men từng bánh. Điều này giúp quỹ đạo dự đoán phản ánh độ trễ đạt vận tốc tham chiếu thay vì giả thiết vận tốc thay đổi tức thời.

Trong Navigation Stack Nav2, bộ điều khiển DWB là phiên bản thuộc họ DWA. Nó lấy mẫu vận tốc, mô phỏng các quỹ đạo và sử dụng các bộ đánh giá gọi là critics để chấm điểm. DWB có thể cấu hình lấy mẫu $v_x$, $v_y$ và $\omega_z$ bằng các tham số vx_samples, vy_samples và vtheta_samples.

### 1.5.3. Hàm mục tiêu DWA

Một hàm mục tiêu cho robot omni có thể xây dựng:

$$
J_{\rm DWA}
=w_gJ_{\rm goal}
+w_pJ_{\rm path}
+w_oJ_{\rm obstacle}
+w_vJ_{\rm velocity}
+w_sJ_{\rm smooth}.
\tag{1.7}
$$

Trong đó $J_{\rm goal}$ là khoảng cách cuối quỹ đạo tới mục tiêu cục bộ; $J_{\rm path}$ là sai lệch đến đường tham chiếu; $J_{\rm obstacle}$ phản ánh nguy cơ va chạm; $J_{\rm velocity}$ khuyến khích tiến triển; và $J_{\rm smooth}$ hạn chế việc thay đổi lệnh quá đột ngột. Các hệ số $w$ là trọng số điều chỉnh, không phải thông số cơ học.

Phương án được lựa chọn là

$$
\mathbf u^*=\arg\min_{\mathbf u\in\mathcal U_{\rm safe}}J_{\rm DWA}(\mathbf u),
\tag{1.8}
$$

với $\mathcal U_{\rm safe}$ là tập các lệnh có quỹ đạo dự đoán bảo đảm điều kiện an toàn. Đây là nghiệm tốt nhất trong tập lấy mẫu hữu hạn, không bảo đảm tối ưu liên tục toàn cục.

### 1.5.4. Ưu điểm và giới hạn

DWA có cấu trúc rõ, dễ bổ sung giới hạn vận tốc và gia tốc, phù hợp với môi trường có vật cản mới xuất hiện. Đối với robot omni, việc lấy mẫu vận tốc ngang giúp tăng khả năng cơ động trong lối đi hẹp. Tuy nhiên, số ứng viên tăng rất nhanh khi lấy mẫu ba biến; chất lượng đường phụ thuộc vào bước mẫu và thời gian dự đoán. Các tình huống có vật cản phức tạp có thể làm thuật toán không tìm được lệnh khả thi trong một chu kỳ.

**Vị trí Hình 1.2:** Không gian lấy mẫu DWA ba chiều $(v_x,v_y,\omega_z)$, quỹ đạo dự đoán và phương án được chọn.

## 1.6. Phương pháp Timed Elastic Band (TEB)

### 1.6.1. Nguyên lý

TEB xây dựng quỹ đạo dưới dạng một chuỗi trạng thái và khoảng thời gian giữa các trạng thái. Tên gọi dải đàn hồi thể hiện việc các điểm trung gian có thể dịch chuyển trong tối ưu để tránh vật cản và làm trơn đường, trong khi khoảng thời gian được điều chỉnh để đáp ứng giới hạn vận tốc và gia tốc.

Cấu trúc quỹ đạo:

$$
\mathcal B=\{P_0,\Delta t_0,P_1,\Delta t_1,\ldots,\Delta t_{N-2},P_{N-1}\}.
\tag{1.9}
$$

Với robot omni, trạng thái điểm nút có thể chứa $(x_i,y_i,\theta_i)$; trong bản TEB rút gọn của đề tài, chỉ tối ưu trực tiếp $x_i,y_i$ và $\Delta t_i$, còn vận tốc điều khiển được tính từ các đoạn nối. Cách làm này không tương đương TEB chuẩn đầy đủ.

### 1.6.2. Hàm chi phí và ràng buộc

Bài toán tối ưu có dạng:

$$
\mathcal B^*=\arg\min_{\mathcal B} J_{\rm TEB}(\mathcal B)
\tag{1.10}
$$

với hàm mục tiêu

$$
J_{\rm TEB}
=\lambda_tJ_t+
\lambda_oJ_o+
\lambda_rJ_r+
\lambda_sJ_s+
\lambda_vJ_v+
\lambda_aJ_a.
\tag{1.11}
$$

Các thành phần lần lượt thể hiện tổng thời gian, khoảng cách vật cản, sai lệch tuyến toàn cục, độ mượt và mức vượt giới hạn vận tốc, gia tốc. Với đoạn $P_iP_{i+1}$, vận tốc trung bình được xác định:

$$
v_i=\frac{\lVert P_{i+1}-P_i\rVert}{\Delta t_i}.
\tag{1.12}
$$

Với robot toàn hướng, độ cong đường không ràng buộc hướng thân như Ackermann, nhưng vẫn cần xét giới hạn gia tốc, tốc độ góc và mô-men bánh. Đó là lý do phần mô hình toán ở Chương 2 phải xây dựng phép chuyển đổi giữa vận tốc thân và tốc độ từng bánh.

### 1.6.3. Phương pháp tối ưu

Trong các phiên bản TEB đầy đủ, bài toán có thể giải bằng tối ưu phi tuyến trên cấu trúc đồ thị với ràng buộc cục bộ. Trong dự án, phiên bản MATLAB sử dụng fminsearch để tối ưu tọa độ trung gian và thời gian; phiên bản ROS 2 sử dụng plugin C++ OmniTEB áp dụng tối ưu tọa độ theo phương pháp tìm kiếm cục bộ xác định số vòng lặp.

Sau tối ưu, các đoạn quỹ đạo được lấy mẫu kiểm tra lại với bản đồ chi phí. Việc này cần thiết vì hàm phạt mềm không bảo đảm các ràng buộc an toàn luôn được thỏa mãn tuyệt đối.

**Vị trí Hình 1.3:** Quỹ đạo TEB gồm 7 nút, 6 khoảng thời gian; điều chỉnh nút để tránh vùng vật cản.

## 1.7. Lựa chọn kiến trúc cho nghiên cứu

Hệ thống được lựa chọn gồm A* làm thuật toán toàn cục và hai phương án cục bộ được chạy độc lập trên cùng mô hình robot. Trong MATLAB, DWA và TEB rút gọn sử dụng chung hàm động lực học và cùng điều kiện ban đầu. Trong ROS 2, A* được cấu hình trong Nav2 Planner Server; DWB và OmniTEB được đăng ký trong Controller Server dưới hai tên plugin khác nhau.

Cấu hình này giúp làm rõ tính chất của các bộ local planner mà không phải thay đổi kết cấu robot hoặc hệ truyền động giữa các kịch bản. Các kết quả định lượng chỉ được đưa ra khi có log mô phỏng thực tế ở Chương 4.

## Kết luận chương 1

Chương 1 đã tổng quan cấu trúc hệ thống dẫn đường, phân biệt lập đường toàn cục và lập quỹ đạo cục bộ; trình bày phương pháp A* và tập trung phân tích DWA, TEB. Khả năng chuyển động toàn hướng làm thay đổi không gian điều khiển của bộ lập quỹ đạo từ hai thành phần ở robot Ackermann sang ba thành phần vận tốc của robot omni. Đây là cơ sở để xây dựng mô hình toán và cấu hình hệ điều khiển trong những chương tiếp theo.
