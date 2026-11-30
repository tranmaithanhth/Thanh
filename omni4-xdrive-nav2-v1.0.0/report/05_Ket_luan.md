# KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN

Thuyết minh đã trình bày phương pháp xây dựng hệ thống dẫn đường cho robot di động bốn bánh omni dạng X-drive, tập trung vào mô hình động học và cấu hình hai bộ local planner DWA/TEB. Mô hình toán thể hiện quan hệ giữa ba thành phần vận tốc thân và tốc độ quay của bốn bánh; các phương trình động lực học rút gọn cung cấp cơ sở tính gia tốc và phân phối mô-men động cơ. Chương trình MATLAB và gói ROS 2/Gazebo được tổ chức thành dự án độc lập để không làm thay đổi các mô hình Ackermann trước đây.

Trong ROS 2, hệ thống tích hợp Nav2 Planner Server và Controller Server, cho phép lựa chọn DWB hoặc OmniTEB tại thời điểm gửi FollowPath. Bản OmniTEB là bộ điều khiển nghiên cứu rút gọn, không đồng nhất với bộ TEB chính thức. Mô hình Gazebo sử dụng lực tổng quát tương đương của bánh omni, chưa có cơ cấu con lăn tiếp xúc riêng. Các giới hạn này cần được nêu rõ khi mô tả kết quả.

Hướng phát triển tiếp theo gồm hoàn thiện mô hình con lăn vật lý, bổ sung đo nhiễu và định vị thực tế, mở rộng bộ lập quỹ đạo với ràng buộc động lực học đầy đủ, thực hiện nhiều lần mô phỏng và khảo sát định lượng, sau đó chế tạo robot thử nghiệm để kiểm chứng.

# TÀI LIỆU THAM KHẢO

[1] D. Fox, W. Burgard, S. Thrun, "The Dynamic Window Approach to Collision Avoidance", IEEE Robotics & Automation Magazine, 4(1), 23–33, 1997.

[2] P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths", IEEE Transactions on Systems Science and Cybernetics, 4(2), 100–107, 1968.

[3] C. Rösmann và cộng sự, "Trajectory Modification Considering Dynamic Constraints of Autonomous Robots", ROBOTIK 2012, 2012.

[4] C. Rösmann, F. Hoffmann, T. Bertram, "Integrated Online Trajectory Planning and Optimization in Distinctive Topologies", Robotics and Autonomous Systems, 88, 142–153, 2017.

[5] ROS 2 Navigation2 documentation, DWB Controller và Controller Server. https://docs.nav2.org/

[6] ROS 2 Navigation2 Humble nav2_core::Controller API. https://github.com/ros-navigation/navigation2/tree/humble

[7] M. W. Spong, S. Hutchinson, M. Vidyasagar, Robot Modeling and Control, 2006. Các cơ sở mô hình hóa vật rắn, động học và điều khiển.

[8] Mã nguồn dự án nghiên cứu Omni4 X-drive v1.0.0, repository tranmaithanhth/Thanh, các tệp MATLAB, plugin C++ và YAML cấu hình Nav2.

**Ghi chú:** Số liệu trong bảng thực nghiệm ở Chương 4 để trống cho đến khi có dữ liệu mô phỏng thực tế. Các hình minh họa chỉ đánh dấu vị trí dự kiến chèn, chưa được coi là kết quả đã thu thập.
