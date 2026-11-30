# CHƯƠNG 2. MÔ HÌNH TOÁN CỦA ROBOT DI ĐỘNG BỐN BÁNH OMNI

## 2.1. Cấu trúc cơ khí và quy ước tọa độ

Đối tượng nghiên cứu là robot có bốn bánh omni loại con lăn thụ động, được bố trí theo kết cấu X-drive. Cần phân biệt cấu hình này với robot bốn bánh Mecanum: bánh Mecanum có các con lăn nghiêng khoảng 45 độ đối với trục bánh, còn bánh omni truyền lực theo phương lăn chính và cho phép chuyển động tự do dọc phương con lăn. Trong X-drive, **toàn bộ phương lăn chủ động của bánh omni được đặt nghiêng 45 độ trên thân xe**, không phải góc nghiêng của con lăn bánh Mecanum.

Thân robot được xem như vật rắn có trọng tâm tại gốc hệ tọa độ $O_bx_by_b$, trục $x_b$ hướng về phía trước, trục $y_b$ hướng sang trái và trục $z_b$ hướng lên. Hệ tọa độ cố định $O_wx_wy_w$ được gắn với mặt phẳng làm việc. Góc hướng thân $\theta$ được đo từ $x_w$ tới $x_b$ theo chiều dương ngược kim đồng hồ.

Bốn bánh được đặt tại các tọa độ sau trong hệ thân, với $a$ là nửa khoảng cách hai cầu theo chiều dọc và $b$ là nửa khoảng cách trái–phải:

| Bánh | Ký hiệu | Tọa độ tâm trong hệ thân |
|---|---|---|
| Trước trái | FL | $(a,b)$ |
| Trước phải | FR | $(a,-b)$ |
| Sau trái | RL | $(-a,b)$ |
| Sau phải | RR | $(-a,-b)$ |

Bán kính danh nghĩa của bánh là $r$. Trong mô hình nghiên cứu, $a=0,26$ m, $b=0,22$ m, $r=0,075$ m và khối lượng toàn bộ robot là 18 kg. Các tham số được lưu trong tệp params.m của MATLAB và thẻ plugin tương ứng của mô hình SDF dùng cho Gazebo.

**Vị trí Hình 2.1:** Sơ đồ nhìn từ trên của X-drive, gồm FL/FR/RL/RR, hệ tọa độ thân, hướng truyền lực của từng bánh và tọa độ $(\pm a,\pm b)$.

## 2.2. Điều kiện lăn lý tưởng và mô hình từng bánh

Bánh omni có một hướng lăn chủ động và một hướng chuyển động tương đối tự do nhờ con lăn thụ động. Trong mô hình lý tưởng, vận tốc tại điểm tiếp xúc theo hướng lăn chính liên hệ với tốc độ góc chủ động của bánh, trong khi chuyển động dọc phương con lăn không tạo ràng buộc kiểu bánh thường.

Gọi $\mathbf r_i=[x_i,y_i]^T$ là tọa độ bánh thứ $i$ trong hệ thân và $\mathbf t_i=[t_{ix},t_{iy}]^T$ là vector đơn vị theo phương lăn chủ động. Với vận tốc thân $\mathbf v_b=[v_x,v_y]^T$ và tốc độ quay thân $\omega_z$, vận tốc tại tâm bánh là:

$$
\mathbf v_i=
\begin{bmatrix}v_x\\v_y\end{bmatrix}
+\omega_z
\begin{bmatrix}-y_i\\x_i\end{bmatrix}.
\tag{2.1}
$$

Vì vậy tốc độ góc chủ động của bánh là

$$
\dot\phi_i=
\frac{\mathbf t_i^T\mathbf v_i}{r}
=
\frac{t_{ix}v_x+t_{iy}v_y+
(x_it_{iy}-y_it_{ix})\omega_z}{r}.
\tag{2.2}
$$

Các vector hướng lăn được lựa chọn:

$$
\begin{aligned}
\mathbf t_{FL}&=c[1,-1]^T,&
\mathbf t_{FR}&=c[1,1]^T,\\
\mathbf t_{RL}&=c[1,1]^T,&
\mathbf t_{RR}&=c[1,-1]^T,
\end{aligned}\quad c=\frac{1}{\sqrt 2}.
\tag{2.3}
$$

Quy ước hướng quay dương của từng động cơ được xác định theo các vector này. Trong chế tạo thực, nếu đấu dây hoặc đặt chiều trục ngược quy ước thì phải đổi dấu encoder/mô-men tương ứng.

## 2.3. Thiết lập phương trình động học nghịch

Từ phương trình (2.2) và các tọa độ, hướng lăn của bốn bánh, mô hình động học nghịch được viết:

$$
\begin{bmatrix}
\dot\phi_{FL}\\
\dot\phi_{FR}\\
\dot\phi_{RL}\\
\dot\phi_{RR}
\end{bmatrix}
=
\frac{1}{\sqrt{2}\,r}
\begin{bmatrix}
1&-1&-(a+b)\\
1& 1& (a+b)\\
1& 1&-(a+b)\\
1&-1& (a+b)
\end{bmatrix}
\begin{bmatrix}v_x\\v_y\\\omega_z\end{bmatrix}.
\tag{2.4}
$$

Đặt ma trận Jacobi của robot bằng $\mathbf J\in\mathbb R^{4\times 3}$, ta có biểu diễn ngắn gọn:

$$
\boldsymbol{\dot\phi}=\mathbf J\mathbf u_b.
\tag{2.5}
$$

Ma trận có bốn hàng tương ứng bốn bánh và ba cột tương ứng ba thành phần vận tốc thân. Nếu tốc độ $v_y$ khác không còn $v_x=\omega_z=0$, các bánh nhận tốc độ có dấu đối xứng; robot có thể chuyển động ngang mà không cần đổi hướng thân.

Đối với chuyển động tiến thuần túy, mọi bánh có cùng tốc độ. Đối với quay thân thuần túy, hai nhóm bánh có tốc độ trái dấu và tạo mô-men quay ngược chiều nhau, nhưng tổng vận tốc tịnh tiến của thân bằng không. Các trường hợp đặc biệt này được sử dụng làm bài kiểm tra tính đúng đắn của ma trận động học.

## 2.4. Xây dựng mô hình động học thuận

Do bốn bánh được điều khiển nhưng thân robot chỉ có ba thành phần vận tốc, phương trình động học thuận sử dụng nghịch đảo giả Moore–Penrose:

$$
\mathbf u_b=
\mathbf J^\dagger\boldsymbol{\dot\phi}
=
(\mathbf J^T\mathbf J)^{-1}\mathbf J^T\boldsymbol{\dot\phi}.
\tag{2.6}
$$

Đối với cấu hình đối xứng đã chọn, các cột của $\mathbf J$ trực giao. Ta thu được các công thức cụ thể:

$$
v_x=\frac{r}{4c}
\left(\dot\phi_{FL}+\dot\phi_{FR}+
\dot\phi_{RL}+\dot\phi_{RR}\right).
\tag{2.7}
$$

$$
v_y=\frac{r}{4c}
\left(-\dot\phi_{FL}+\dot\phi_{FR}+
\dot\phi_{RL}-\dot\phi_{RR}\right).
\tag{2.8}
$$

$$
\omega_z=\frac{r}{4c(a+b)}
\left(-\dot\phi_{FL}+\dot\phi_{FR}-
\dot\phi_{RL}+\dot\phi_{RR}\right).
\tag{2.9}
$$

Các phương trình (2.7)–(2.9) cho phép ước lượng vận tốc thân từ tốc độ quay của bốn bánh. Trong điều kiện lý tưởng, kết quả khôi phục đúng ba vận tốc đầu vào. Tuy nhiên, khi có sai số bán kính, trượt tiếp xúc, mất tiếp xúc hoặc bánh không được đặt đúng góc 45 độ, vận tốc ước lượng sẽ sai khác với chuyển động thực tế.

Để chuyển vận tốc trong hệ thân sang hệ tọa độ cố định, sử dụng ma trận quay:

$$
\begin{bmatrix}
\dot x\\\dot y\\\dot\theta
\end{bmatrix}
=
\begin{bmatrix}
\cos\theta&-\sin\theta&0\\
\sin\theta&\cos\theta&0\\
0&0&1
\end{bmatrix}
\begin{bmatrix}
v_x\\v_y\\\omega_z
\end{bmatrix}.
\tag{2.10}
$$

Điểm quan trọng là góc hướng thân và hướng vận tốc tịnh tiến không bắt buộc trùng nhau. Ví dụ, khi $\theta=0$, $v_x=0$, $v_y>0$, robot chuyển động dọc trục $y_w$ mà không đổi $\theta$.

**Vị trí Hình 2.2:** Chuyển động tiến, ngang, chéo và quay độc lập của robot bốn bánh omni; hướng quay các bánh theo quy ước.

## 2.5. Xét quan hệ lực và mô-men bánh xe

Mặc dù trọng tâm chương này là động học, cần trình bày ngắn gọn quan hệ mô-men bánh–lực tổng quát để xây dựng bộ mô phỏng có giới hạn cơ cấu chấp hành.

Gọi $\boldsymbol\tau=[\tau_{FL},\tau_{FR},\tau_{RL},\tau_{RR}]^T$ là vector mô-men chủ động của bốn bánh. Theo nguyên lý công suất ảo của hệ lý tưởng, công suất truyền động là

$$
P=\boldsymbol\tau^T\boldsymbol{\dot\phi}
=\boldsymbol\tau^T\mathbf J\mathbf u_b
=\mathbf u_b^T\mathbf J^T\boldsymbol\tau.
\tag{2.11}
$$

Do đó, lực và mô-men tổng quát trên thân robot được xác định:

$$
\mathbf W=
\begin{bmatrix}F_x\\F_y\\M_z\end{bmatrix}
=\mathbf J^T\boldsymbol\tau.
\tag{2.12}
$$

Đối với lực tổng quát mong muốn $\mathbf W_d$, một cách phân phối mô-men cho bốn bánh là nghiệm chuẩn nhỏ nhất:

$$
\boldsymbol\tau_d=
\mathbf J(\mathbf J^T\mathbf J)^{-1}\mathbf W_d.
\tag{2.13}
$$

Mô-men cần được giới hạn theo giá trị cực đại của động cơ. Trong chương trình nghiên cứu, giới hạn mô-men của mỗi bánh đặt bằng 1,8 Nm. Việc giới hạn đồng tỷ lệ các mô-men cho phép giữ nguyên tương quan lệnh nhưng giảm lực tổng quát khi một bánh đạt giới hạn.

Các biểu thức trên chỉ đúng trong giả thiết phân bố lực lý tưởng. Nếu muốn khảo sát trượt con lăn và lực tiếp xúc thực, cần xây dựng mô hình phức tạp hơn cho từng tiếp xúc và định dạng hệ ma sát bất đẳng hướng.

## 2.6. Mô hình động lực học thân robot phục vụ mô phỏng

Đối với mô hình thân cứng chuyển động trong mặt phẳng, sử dụng trạng thái

$$
\mathbf X=[x,y,\theta,v_x,v_y,\omega_z]^T.
\tag{2.14}
$$

Xét ma sát nhớt tương đương $\mathbf D=\mathrm{diag}(c_x,c_y,c_\omega)$ và lực tổng quát $\mathbf W=[F_x,F_y,M_z]^T$. Các phương trình Newton–Euler trong hệ thân được biểu diễn:

$$
\begin{aligned}
m\dot v_x&=F_x+m\omega_zv_y-c_xv_x,\\
m\dot v_y&=F_y-m\omega_zv_x-c_yv_y,\\
I_z\dot\omega_z&=M_z-c_\omega\omega_z.
\end{aligned}
\tag{2.15}
$$

Kết hợp phương trình (2.10) và (2.15) ta thu được hệ sáu trạng thái của robot. Chương trình MATLAB giải hệ này bằng phương pháp RK4 với bước 0,04 s. Bộ điều khiển vận tốc xác định gia tốc yêu cầu, sau đó quy đổi thành lực tổng quát và mô-men các bánh theo phương trình (2.13).

Các giá trị trong mã nguồn được tổng hợp:

| Thông số | Ký hiệu | Giá trị mô hình |
|---|---|---:|
| Khối lượng robot | $m$ | 18 kg |
| Mô-men quán tính trục đứng quy đổi | $I_z$ | 1,45 kg.m² |
| Nửa khoảng cách dọc | $a$ | 0,26 m |
| Nửa khoảng cách ngang | $b$ | 0,22 m |
| Bán kính bánh | $r$ | 0,075 m |
| Mô-men cực đại mỗi bánh | $\tau_{\max}$ | 1,8 Nm |
| Vận tốc dọc/ngang giới hạn | $v_{\max}$ | 0,85 m/s |
| Vận tốc góc giới hạn | $\omega_{\max}$ | 1,2 rad/s |

Các giá trị là tham số nghiên cứu lựa chọn cho mô phỏng, không phải thông số đo kiểm của một robot chế tạo. Khi có robot thực tế, cần thay bằng số liệu đo khối lượng, quán tính, đặc tính động cơ và bánh.

## 2.7. Mô hình và giới hạn mô phỏng Gazebo

Gazebo sử dụng một mô hình SDF gồm thân robot và bốn bánh có khớp quay. Trong bản v1.0.0, để giảm độ phức tạp, cơ cấu con lăn thụ động chưa được biểu diễn bằng các vật rắn riêng biệt. Plugin Gazebo nhận lệnh vận tốc thân từ Nav2, tính lực cần thiết bằng bộ điều khiển và quy đổi thành mô-men bánh ảo qua ma trận $\mathbf J$. Lực và mô-men tổng quát giới hạn sau đó được tác động lên thân xe để bộ giải vật lý cập nhật trạng thái.

Cần hiểu chính xác rằng mô hình này là **mô phỏng tác động lực tổng quát tương đương của truyền động omni**, không phải mô phỏng chi tiết các con lăn, điểm tiếp xúc và sự trượt. Hệ số ma sát thấp được sử dụng ở các hình cầu bánh hiển thị nhằm tránh hình học va chạm của bánh hình cầu cản chuyển động ngang. Phương pháp phù hợp để phát triển và kiểm tra cấu trúc dẫn đường nhưng chưa thích hợp để kết luận về hiệu suất bám hoặc khả năng leo dốc thực tế của bánh omni.

Đối với khảo sát địa hình, hàm độ cao MATLAB có thể tạo thành phần trọng trường theo gradient; Gazebo có một thế giới dốc thử nghiệm riêng. Tuy nhiên, cần xây dựng mô hình con lăn vật lý hoặc ma sát được hiệu chỉnh trước khi sử dụng những kết quả này để đánh giá định lượng lực bám khi lên dốc.

## Kết luận chương 2

Chương 2 đã xây dựng mô hình động học robot bốn bánh omni X-drive thông qua phương trình từng bánh, ma trận Jacobi, phép biến đổi động học thuận/nghịch và quan hệ vận tốc trong hệ tọa độ cố định. Khác với robot kiểu ô tô, hệ có khả năng điều khiển độc lập ba thành phần vận tốc $(v_x,v_y,\omega_z)$. Các quan hệ mô-men bánh, lực tổng quát và phương trình Newton–Euler được bổ sung ở mức cần thiết để xây dựng chương trình mô phỏng trên MATLAB và ROS 2/Gazebo.
