# THUYẾT MINH CHUYÊN ĐỀ

**NGHIÊN CỨU HỆ THỐNG DẪN ĐƯỜNG CHO ROBOT DI ĐỘNG BỐN BÁNH OMNI TRÊN MATLAB VÀ ROS 2/GAZEBO**

**Đối tượng:** Robot di động bốn bánh omni bố trí theo cơ cấu X-drive, có khả năng chuyển động toàn hướng trong mặt phẳng.

**Nền tảng thực hiện:** MATLAB, ROS 2 Humble, Gazebo Classic 11, Navigation Stack Nav2.

## MỞ ĐẦU

Robot di động tự hành được nghiên cứu và sử dụng trong nhiều lĩnh vực như vận chuyển, giám sát, kiểm tra và phục vụ trong những môi trường làm việc có yêu cầu tự động hóa. Một vấn đề quan trọng khi xây dựng robot di động là xác định quỹ đạo chuyển động phù hợp với cấu trúc cơ khí, khả năng cơ động và điều kiện môi trường. Trong đó, hệ thống dẫn đường giữ vai trò lựa chọn đường đi tới mục tiêu và điều chỉnh vận tốc khi phát hiện vật cản.

Robot có cơ cấu lái kiểu ô tô chịu ràng buộc không trượt ngang tại các bánh, nên không thể dịch chuyển ngang tức thời. Ngược lại, robot sử dụng bánh omni có các con lăn thụ động xung quanh và bố trí bánh theo những phương nhất định có thể tạo chuyển động theo phương dọc, phương ngang và chuyển động quay tương đối độc lập. Khả năng toàn hướng là ưu điểm quan trọng trong không gian làm việc hạn chế, tuy nhiên cũng đặt ra yêu cầu xây dựng đúng ma trận phân bố vận tốc và các giới hạn lực, mô-men bánh xe.

Chuyên đề xây dựng mô hình robot bốn bánh omni X-drive làm đối tượng nghiên cứu. Từ cấu trúc cơ khí, hệ tọa độ và điều kiện lăn lý tưởng, tiến hành thiết lập mô hình động học thuận, động học nghịch, chuyển đổi vận tốc thân sang tốc độ từng bánh. Trên cơ sở đó, xây dựng mô hình mô phỏng trên MATLAB và ROS 2/Gazebo, đồng thời nghiên cứu việc cấu hình hệ thống dẫn đường Nav2 với thuật toán lập đường toàn cục A* và hai phương pháp lập quỹ đạo cục bộ là DWA và TEB.

Cần phân biệt rõ phương pháp nghiên cứu với mô hình bánh xe vật lý. Chương trình MATLAB sử dụng mô hình động lực học phẳng của thân robot và mô-men bánh giới hạn. Mô hình Gazebo sử dụng lực tổng quát tương đương quy đổi từ các mô-men bánh omni, chưa mô tả hình học tiếp xúc chi tiết của từng con lăn. Do đó, kết quả của hai chương trình phục vụ khảo sát động học, điều khiển và dẫn đường trong phạm vi giả thiết đã xác định; chưa phải dữ liệu thực nghiệm trên robot chế tạo.

### Mục tiêu và nhiệm vụ nghiên cứu

Các nhiệm vụ nghiên cứu gồm: tổng quan hệ thống dẫn đường và thuật toán DWA, TEB; xây dựng mô hình toán robot omni bốn bánh; thiết kế chương trình điều khiển và cấu hình local planner trong Nav2; triển khai mô phỏng, thu thập các đại lượng trạng thái và xây dựng chỉ tiêu đánh giá kết quả.

### Bố cục thuyết minh

Nội dung được tổ chức trong bốn chương: Chương 1 giới thiệu hệ thống dẫn đường robot di động, tập trung DWA và TEB; Chương 2 xây dựng mô hình toán robot bốn bánh omni, trọng tâm là động học; Chương 3 trình bày chương trình điều khiển và cấu hình Navigation Stack Nav2; Chương 4 trình bày môi trường mô phỏng, kịch bản thử nghiệm và phương pháp đánh giá kết quả trên MATLAB, ROS 2/Gazebo.
