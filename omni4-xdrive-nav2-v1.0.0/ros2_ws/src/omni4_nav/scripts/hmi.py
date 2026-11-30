#!/usr/bin/env python3
"""Omni4 X-drive HMI: manual, Nav2 A* + DWB, and Nav2 A* + OmniTEB.

Automatic mode runs ComputePathToPose (GridBased A*) then FollowPath with
controller_id DWB or OmniTEB. The Stop Auto button requests *action cancel*,
not just Twist(0). This GUI uses one rclpy executor in Tk's event loop.

Do NOT run a separate send_goal.py / teleop publisher at the same time.
"""
import csv
import math
from collections import deque
from datetime import datetime
from pathlib import Path
from time import monotonic
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from plotting import (load_scenario, load_matlab_csv, tuples_to_rows,
                      save_csv as write_plot_csv, create_dashboard_figure,
                      draw_dashboard, export_png_set)

HEADERS = [
    "t_s", "x_m", "y_m", "yaw_rad", "vx_m_s", "vy_m_s", "wz_rad_s",
    "vx_cmd_m_s", "vy_cmd_m_s", "wz_cmd_rad_s",
    "tau_fl_nm", "tau_fr_nm", "tau_rl_nm", "tau_rr_nm"
]


class Omni4HMI(Node):
    """Tk and ROS callbacks execute in the same thread via spin_once()."""

    AUTO_MODES = ("PLANNING", "WAIT_FOLLOW", "FOLLOWING", "CANCELING")

    def __init__(self):
        super().__init__(
            "omni4_hmi",
            parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.cmd_publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_command, 10)
        self.create_subscription(
            JointState, "/omni4/wheel_state", self.on_wheels, 10
        )
        self.plan_client = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose"
        )
        self.follow_client = ActionClient(self, FollowPath, "follow_path")

        self.t0 = monotonic()
        self.samples = deque(maxlen=7000)
        self.last_odom = None
        self.last_cmd = [0.0, 0.0, 0.0]
        self.last_tau = [0.0] * 4
        # Same obstacle coordinates/radii and robot footprint as MATLAB and Nav2 map.
        self.scenario = load_scenario()
        self.matlab_data = {}
        self.auto_logs = {}
        self.auto_paths = {}
        self.current_run_log = []
        self.record_current = False
        self.global_path = []
        self.active_goal = None
        self.mode = "IDLE"
        self._run_id = 0
        self._stop_requested = False
        self._plan_goal_handle = None
        self._follow_goal_handle = None
        self._cancel_sent_to = None
        self._closing = False
        self._chosen_controller = "DWB"
        self._message = "Sẵn sàng. Chờ dữ liệu odometry."

        self.window = tk.Tk()
        self.window.title("OMNI4 — HMI MATLAB | MANUAL / DWA / TEB")
        self.window.geometry("1160x860")
        self.window.minsize(950, 720)

        top = ttk.Frame(self.window, padding=(14, 9))
        top.pack(fill="x")
        ttk.Label(
            top, text="ROBOT DI ĐỘNG 4 BÁNH OMNI — X-DRIVE",
            font=("Arial", 16, "bold")
        ).pack(anchor="w")
        ttk.Label(
            top,
            text="Tự động: Nav2 A* + DWA (DWB) hoặc A* + OmniTEB rút gọn  |  "
                 "Chỉ sử dụng một nguồn /cmd_vel tại một thời điểm."
        ).pack(anchor="w", pady=(3, 0))

        container = ttk.Frame(self.window, padding=(12, 4))
        container.pack(fill="x")
        container.columnconfigure(0, weight=1)
        container.columnconfigure(1, weight=1)

        manual_box = ttk.LabelFrame(
            container, text="1. ĐIỀU KHIỂN THỦ CÔNG", padding=9
        )
        manual_box.grid(row=0, column=0, sticky="nsew", padx=(0, 8))
        self.sliders = []
        for label, limit in [
            ("vx — Tiến/lùi (m/s)", 0.85),
            ("vy — Ngang trái/phải (m/s)", 0.85),
            ("wz — Quay (rad/s)", 1.2)
        ]:
            ttk.Label(manual_box, text=label).pack(anchor="w")
            v = tk.DoubleVar(value=0.0)
            tk.Scale(
                manual_box, from_=-limit, to=limit, resolution=0.05,
                orient="horizontal", variable=v, length=470
            ).pack(fill="x", pady=(0, 1))
            self.sliders.append(v)
        row = ttk.Frame(manual_box)
        row.pack(fill="x", pady=(7, 0))
        self.manual_button = ttk.Button(
            row, text="BẬT MANUAL", command=self.start_manual
        )
        self.manual_button.pack(side="left", padx=(0, 7))
        self.manual_stop_button = ttk.Button(
            row, text="DỪNG MANUAL", command=self.stop_manual
        )
        self.manual_stop_button.pack(side="left")

        auto_box = ttk.LabelFrame(
            container, text="2. DẪN ĐƯỜNG TỰ ĐỘNG NAV2", padding=9
        )
        auto_box.grid(row=0, column=1, sticky="nsew", padx=(8, 0))
        ttk.Label(auto_box, text="Local planner").grid(
            row=0, column=0, sticky="w", pady=5
        )
        self.planner_text = tk.StringVar(value="DWA — DWB (Nav2)")
        self.planner_combo = ttk.Combobox(
            auto_box, state="readonly", width=28, textvariable=self.planner_text,
            values=("DWA — DWB (Nav2)", "TEB — OmniTEB (rút gọn)")
        )
        self.planner_combo.grid(row=0, column=1, columnspan=2, sticky="ew")
        self.goal_vars = {}
        for index, (key, caption, value) in enumerate([
            ("x", "Đích X (m)", "4.0"),
            ("y", "Đích Y (m)", "3.4"),
            ("yaw", "Góc đích (độ)", "0.0")
        ], start=1):
            ttk.Label(auto_box, text=caption).grid(
                row=index, column=0, sticky="w", pady=6
            )
            var = tk.StringVar(value=value)
            ttk.Entry(auto_box, textvariable=var, width=12).grid(
                row=index, column=1, sticky="w", pady=6
            )
            self.goal_vars[key] = var

        self.auto_button = ttk.Button(
            auto_box, text="▶ CHẠY TỰ ĐỘNG", command=self.start_auto
        )
        self.auto_button.grid(row=4, column=0, columnspan=2,
                              sticky="ew", pady=(12, 6))
        self.cancel_button = ttk.Button(
            auto_box, text="■ HỦY TỰ ĐỘNG", command=self.cancel_auto
        )
        self.cancel_button.grid(row=5, column=0, columnspan=2,
                                sticky="ew", pady=3)
        ttk.Label(
            auto_box,
            text="Click đúp trên biểu đồ XY để đặt vị trí đích."
        ).grid(row=6, column=0, columnspan=3, sticky="w", pady=(9, 0))
        auto_box.columnconfigure(1, weight=1)

        row = ttk.Frame(self.window, padding=(12, 7))
        row.pack(fill="x")
        ttk.Button(row, text="LƯU CSV", command=self.save_csv).pack(
            side="left", padx=(0, 7)
        )
        ttk.Button(row, text="XUẤT 6 ĐỒ THỊ PNG", command=self.export_plots).pack(
            side="left", padx=(0, 7)
        )
        ttk.Button(row, text="NẠP CSV MATLAB/ROS", command=self.import_matlab).pack(
            side="left", padx=(0, 7)
        )
        ttk.Button(row, text="XÓA ĐỒ THỊ", command=self.clear_plot).pack(
            side="left"
        )
        self.mode_label = tk.StringVar(value="CHẾ ĐỘ: GIÁM SÁT")
        ttk.Label(
            row, textvariable=self.mode_label, font=("Arial", 10, "bold")
        ).pack(side="left", padx=22)
        self.status = tk.StringVar(value=self._message)
        ttk.Label(
            self.window, textvariable=self.status, wraplength=1110
        ).pack(fill="x", padx=14, pady=(0, 4))

        self.fig, self.plot_axes = create_dashboard_figure()
        self.ax_xy = self.plot_axes[0]
        self.ax_vel = self.plot_axes[2]
        self.canvas = FigureCanvasTkAgg(self.fig, master=self.window)
        self.canvas.get_tk_widget().pack(
            fill="both", expand=True, padx=12, pady=(0, 10)
        )
        self.canvas.mpl_connect("button_press_event", self.on_map_click)

        self.window.protocol("WM_DELETE_WINDOW", self.close)
        self.update_button_states()
        self.window.after(35, self.ros_tick)
        self.window.after(450, self.update_graphs)

    def say(self, text):
        self._message = str(text)
        self.status.set(self._message)
        self.mode_label.set(
            "CHẾ ĐỘ: " + {
                "IDLE": "GIÁM SÁT",
                "MANUAL": "THỦ CÔNG",
                "PLANNING": "TỰ ĐỘNG / TÍNH A*",
                "WAIT_FOLLOW": "TỰ ĐỘNG / GỬI FOLLOWPATH",
                "FOLLOWING": "TỰ ĐỘNG / ĐANG DI CHUYỂN",
                "CANCELING": "TỰ ĐỘNG / ĐANG HỦY"
            }.get(self.mode, self.mode)
        )
        self.get_logger().info(self._message)

    def update_button_states(self):
        automatic = self.mode in self.AUTO_MODES
        self.manual_button.configure(state="disabled" if automatic else "normal")
        self.manual_stop_button.configure(
            state="normal" if self.mode == "MANUAL" else "disabled"
        )
        self.auto_button.configure(state="normal" if self.mode in ("IDLE", "MANUAL") else "disabled")
        self.cancel_button.configure(state="normal" if automatic else "disabled")
        self.planner_combo.configure(state="disabled" if automatic else "readonly")

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        v = msg.twist.twist
        self.last_odom = (p.x, p.y, yaw)
        sample = (
            monotonic() - self.t0, p.x, p.y, yaw,
            v.linear.x, v.linear.y, v.angular.z,
            *self.last_cmd, *self.last_tau
        )
        self.samples.append(sample)
        if self.record_current:
            self.current_run_log.append(sample)

    def on_command(self, msg):
        self.last_cmd = [
            msg.linear.x, msg.linear.y, msg.angular.z
        ]

    def on_wheels(self, msg):
        # Publish order in the plugin is FL,FR,RL,RR.
        self.last_tau = (
            list(msg.effort[:4]) + [0.0] * 4
        )[:4]

    def start_manual(self):
        if self.mode in self.AUTO_MODES:
            messagebox.showwarning(
                "Điều khiển", "Hãy HỦY TỰ ĐỘNG và chờ hủy xong trước."
            )
            return
        if self.mode != "MANUAL" and not messagebox.askyesno(
            "Kiểm tra nguồn lệnh",
            "Hãy chắc chắn không có send_goal.py hoặc Nav2 FollowPath "
            "khác đang điều khiển robot.\nBật MANUAL?"
        ):
            return
        self.mode = "MANUAL"
        self.say("Đang điều khiển thủ công bằng vx, vy, wz.")
        self.update_button_states()

    def stop_manual(self):
        if self.mode != "MANUAL":
            return
        self.mode = "IDLE"
        for v in self.sliders:
            v.set(0.0)
        self.cmd_publisher.publish(Twist())
        self.say("Đã dừng MANUAL. Có thể bắt đầu điều hướng tự động.")
        self.update_button_states()

    def make_pose(self, x, y, yaw_radians):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw_radians / 2.0)
        pose.pose.orientation.w = math.cos(yaw_radians / 2.0)
        return pose

    def start_auto(self):
        if self.mode in self.AUTO_MODES:
            self.say("Robot đã nhận lệnh tự động. Hãy hủy trước khi gửi đích khác.")
            return
        if self.last_odom is None:
            messagebox.showwarning(
                "Thiếu odometry", "Chưa có /odom. Kiểm tra plugin Omni4 trong Gazebo."
            )
            return
        try:
            x = float(self.goal_vars["x"].get())
            y = float(self.goal_vars["y"].get())
            yaw_deg = float(self.goal_vars["yaw"].get())
            if not all(math.isfinite(t) for t in (x, y, yaw_deg)):
                raise ValueError("Vị trí và góc đích phải là số hữu hạn.")
            if not (-4.8 <= x <= 4.8 and -4.8 <= y <= 4.8):
                raise ValueError("Đích nằm ngoài bản đồ phẳng X,Y ∈ [-4.8,4.8] m.")
        except ValueError as error:
            messagebox.showerror("Đích không hợp lệ", str(error))
            return

        if not self.plan_client.server_is_ready():
            messagebox.showwarning(
                "Planner chưa sẵn sàng",
                "Không thấy action /compute_path_to_pose. "
                "Kiểm tra /planner_server đã active."
            )
            return
        if not self.follow_client.server_is_ready():
            messagebox.showwarning(
                "Controller chưa sẵn sàng",
                "Không thấy action /follow_path. "
                "Kiểm tra /controller_server đã active."
            )
            return

        if self.mode == "MANUAL":
            self.stop_manual()

        self._run_id += 1
        run = self._run_id
        self._stop_requested = False
        self._plan_goal_handle = None
        self._follow_goal_handle = None
        self._cancel_sent_to = None
        self._chosen_controller = (
            "OmniTEB" if self.planner_text.get().startswith("TEB") else "DWB"
        )
        self.active_goal = (x, y)
        self.global_path = []
        # Each auto run starts a separate time-aligned data set, so DWB
        # and OmniTEB may be superimposed without mixing pre-run samples.
        self.current_run_log = []
        self.record_current = True
        self.mode = "PLANNING"
        self.update_button_states()
        self.say(
            "Đang lập đường A* đến (%.2f, %.2f), góc %.1f°, controller=%s."
            % (x, y, yaw_deg, self._chosen_controller)
        )

        try:
            goal = ComputePathToPose.Goal()
            goal.goal = self.make_pose(x, y, math.radians(yaw_deg))
            goal.planner_id = "GridBased"
            # Our simulation uses fixed map->odom, so odom pose equals map pose.
            goal.start = self.make_pose(*self.last_odom)
            goal.use_start = True
            future = self.plan_client.send_goal_async(goal)
            future.add_done_callback(
                lambda f, run_id=run: self.on_plan_accepted(f, run_id)
            )
        except Exception as exc:
            self.finish_auto("Không gửi được yêu cầu A*: " + str(exc))

    def current(self, run):
        return run == self._run_id and not self._closing

    def on_plan_accepted(self, future, run):
        if not self.current(run):
            return
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.finish_auto("Planner Server từ chối yêu cầu tính A*.")
                return
            self._plan_goal_handle = handle
            result_future = handle.get_result_async()
            result_future.add_done_callback(
                lambda f, run_id=run: self.on_plan_result(f, run_id)
            )
            if self._stop_requested:
                self.send_cancel(handle)
            else:
                self.say("A* đã nhận yêu cầu. Đang chờ đường toàn cục...")
        except Exception as exc:
            self.finish_auto("Lỗi nhận yêu cầu A*: " + str(exc))

    def on_plan_result(self, future, run):
        if not self.current(run):
            return
        try:
            action_result = future.result()
            if self._stop_requested:
                self.finish_auto("Đã hủy chuyến đi trước khi chạy FollowPath.")
                return
            if action_result.status != GoalStatus.STATUS_SUCCEEDED:
                self.finish_auto(
                    "A* không tìm được đường. Mã trạng thái: "
                    + str(action_result.status)
                )
                return
            path = action_result.result.path
            if len(path.poses) < 2:
                self.finish_auto("A* trả về đường trống hoặc quá ngắn.")
                return
            self.global_path = [
                (p.pose.position.x, p.pose.position.y) for p in path.poses
            ]
            follow_goal = FollowPath.Goal()
            follow_goal.path = path
            follow_goal.controller_id = self._chosen_controller
            follow_goal.goal_checker_id = "goal_checker"
            self.mode = "WAIT_FOLLOW"
            self.update_button_states()
            self.say(
                "Đã có đường A* (%d điểm). Đang gửi FollowPath bằng %s..."
                % (len(path.poses), self._chosen_controller)
            )
            go = self.follow_client.send_goal_async(
                follow_goal, feedback_callback=self.on_follow_feedback
            )
            go.add_done_callback(
                lambda f, run_id=run: self.on_follow_accepted(f, run_id)
            )
        except Exception as exc:
            self.finish_auto("Lỗi nhận kết quả A* hoặc gửi FollowPath: " + str(exc))

    def on_follow_accepted(self, future, run):
        if not self.current(run):
            return
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.finish_auto(
                    "Controller Server từ chối FollowPath (%s). "
                    "Kiểm tra plugin đang active." % self._chosen_controller
                )
                return
            self._follow_goal_handle = handle
            result_future = handle.get_result_async()
            result_future.add_done_callback(
                lambda f, run_id=run: self.on_follow_result(f, run_id)
            )
            if self._stop_requested:
                self.send_cancel(handle)
            else:
                self.mode = "FOLLOWING"
                self.say(
                    "ĐANG TỰ ĐỘNG: A* + %s. Nhấn HỦY TỰ ĐỘNG để dừng."
                    % self._chosen_controller
                )
                self.update_button_states()
        except Exception as exc:
            self.finish_auto("Lỗi FollowPath: " + str(exc))

    def on_follow_feedback(self, feedback_message):
        if self.mode != "FOLLOWING":
            return
        # Nav2 fields vary slightly by distribution; read only if present.
        feedback = feedback_message.feedback
        distance = getattr(feedback, "distance_to_goal", None)
        if distance is not None:
            self.status.set(
                "%s | còn %.2f m tới đích." % (self._message, distance)
            )

    def on_follow_result(self, future, run):
        if not self.current(run):
            return
        try:
            result = future.result()
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self.finish_auto(
                    "HOÀN THÀNH: A* + %s đã tới đích." % self._chosen_controller
                )
            elif self._stop_requested or result.status == GoalStatus.STATUS_CANCELED:
                self.finish_auto(
                    "Đã hủy FollowPath (%s)." % self._chosen_controller
                )
            else:
                # In ROS 2 Humble FollowPath action often has an empty result:
                # status 6 = ABORTED, not the underlying controller exception.
                # The exception text is logged by /controller_server.
                underlying = result.result
                error_code = getattr(underlying, "error_code", None)
                error_message = getattr(underlying, "error_msg", None)
                detail = ""
                if error_code is not None:
                    detail += " error_code=%s." % error_code
                if error_message:
                    detail += " %s" % error_message
                self.finish_auto(
                    "Điều hướng %s ABORTED (status=%s).%s "
                    "Kiểm tra log [controller_server] ở Terminal chạy Gazebo: "
                    "các dòng 'OmniTEB', 'Controller patience exceeded', "
                    "'Failed to obtain robot pose' hoặc 'Failed to make progress'."
                    % (self._chosen_controller, result.status, detail)
                )
        except Exception as exc:
            self.finish_auto("Không lấy được kết quả FollowPath: " + str(exc))

    def cancel_auto(self):
        if self.mode not in self.AUTO_MODES:
            self.say("Không có tác vụ tự động đang chạy trong HMI.")
            return
        if self._stop_requested:
            self.say("Đã gửi yêu cầu hủy. Đang chờ Nav2 phản hồi...")
            return
        self._stop_requested = True
        self.mode = "CANCELING"
        self.update_button_states()
        self.say("Đã yêu cầu HỦY TỰ ĐỘNG; đang chờ Nav2 xác nhận dừng.")
        if self._follow_goal_handle is not None:
            self.send_cancel(self._follow_goal_handle)
        elif self._plan_goal_handle is not None:
            self.send_cancel(self._plan_goal_handle)
        # If the action goal has not been accepted yet, its callback cancels it.

    def send_cancel(self, handle):
        if handle is self._cancel_sent_to:
            return
        self._cancel_sent_to = handle
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(self.on_cancel_reply)
        except Exception as exc:
            self.say("Không gửi được yêu cầu hủy: %s. Kiểm tra Nav2!" % exc)

    def on_cancel_reply(self, future):
        if self.mode != "CANCELING":
            return
        try:
            answer = future.result()
            count = len(answer.goals_canceling) if answer else 0
            if count:
                self.say("Nav2 đã nhận yêu cầu hủy; chờ kết thúc action...")
            elif self.mode == "CANCELING":
                self.say(
                    "Nav2 chưa xác nhận hủy (goal có thể đã kết thúc). "
                    "Chờ kết quả FollowPath."
                )
        except Exception as exc:
            self.say("Lỗi xác nhận hủy từ Nav2: %s." % exc)

    def finish_auto(self, message):
        self.record_current = False
        if len(self.current_run_log) > 1:
            self.auto_logs[self._chosen_controller] = list(self.current_run_log)
            self.auto_paths[self._chosen_controller] = list(self.global_path)
        self.mode = "IDLE"
        self._stop_requested = False
        self._plan_goal_handle = None
        self._follow_goal_handle = None
        self._cancel_sent_to = None
        self.say(message)
        self.update_button_states()

    def on_map_click(self, event):
        if (
            event.dblclick and event.inaxes is self.ax_xy and
            event.xdata is not None and event.ydata is not None and
            self.mode not in self.AUTO_MODES
        ):
            x, y = float(event.xdata), float(event.ydata)
            if -4.8 <= x <= 4.8 and -4.8 <= y <= 4.8:
                self.goal_vars["x"].set("%.2f" % x)
                self.goal_vars["y"].set("%.2f" % y)
                self.say(
                    "Đã đặt đích bằng click đúp: (%.2f, %.2f)." % (x, y)
                )

    def get_plot_datasets(self):
        """Use separate timestamps per experiment for fair DWA/TEB comparison."""
        sources = {}
        if self.auto_logs.get("DWB"):
            sources["ROS DWA (DWB)"] = tuples_to_rows(self.auto_logs["DWB"])
        if self.auto_logs.get("OmniTEB"):
            sources["ROS TEB (OmniTEB)"] = tuples_to_rows(self.auto_logs["OmniTEB"])
        if self.record_current and self.current_run_log:
            key = "ROS DWA (đang chạy)" if self._chosen_controller == "DWB" \
                  else "ROS TEB (đang chạy)"
            sources[key] = tuples_to_rows(self.current_run_log)
        if not sources and self.samples:
            sources["ROS thủ công"] = tuples_to_rows(list(self.samples))
        sources.update(self.matlab_data)
        return sources

    def get_plot_routes(self):
        routes = {
            "ROS DWB": self.auto_paths.get("DWB", []),
            "ROS OmniTEB": self.auto_paths.get("OmniTEB", [])
        }
        if self.global_path and self.record_current:
            routes["đang chạy"] = self.global_path
        return routes

    def import_matlab(self):
        files = filedialog.askopenfilenames(
            parent=self.window,
            title="Nạp CSV mô phỏng MATLAB hoặc ROS 2",
            filetypes=[("CSV kết quả MATLAB/ROS", "*.csv"), ("Tất cả tệp", "*.*")]
        )
        if not files:
            return
        loaded = []
        for filename in files:
            try:
                rows = load_matlab_csv(filename)
                stem = Path(filename).stem.lower()
                is_ros = stem.startswith("ros_") or "dwb" in stem or "omniteb" in stem
                origin = "ROS" if is_ros else "MATLAB"
                if "dwa" in stem or "dwb" in stem:
                    label = origin + " DWA" + (" (CSV)" if is_ros else "")
                elif "teb" in stem:
                    label = origin + " TEB" + (" (CSV)" if is_ros else "")
                else:
                    label = origin + ": " + Path(filename).stem
                self.matlab_data[label] = rows
                loaded.append("%s (%d mẫu)" % (label, len(rows)))
            except (OSError, ValueError) as exc:
                messagebox.showerror(
                    "Không thể nạp dữ liệu MATLAB",
                    "%s\n%s" % (filename, exc)
                )
        if loaded:
            self.say("Đã nạp CSV: " + ", ".join(loaded))

    def export_plots(self):
        datasets = self.get_plot_datasets()
        if not any(datasets.values()):
            messagebox.showwarning(
                "Chưa có dữ liệu",
                "Hãy chạy robot hoặc nạp CSV MATLAB trước khi xuất đồ thị."
            )
            return
        output = Path.home() / "omni4_logs" / (
            "compare_" + datetime.now().strftime("%Y%m%d_%H%M%S")
        )
        try:
            pngs, stats_csv = export_png_set(
                output, datasets, self.scenario, self.get_plot_routes(),
                self.active_goal,
                prefix="omni4_MATLAB_ROS2"
            )
            for label, rows in datasets.items():
                filename = label.lower().replace(" ", "_").replace("(", "").replace(")", "")
                write_plot_csv(output / (filename + ".csv"), rows)
            self.say("Đã xuất %d ảnh PNG, %d CSV và bảng đánh giá: %s" % (
                len(pngs), len(datasets), output
            ))
            messagebox.showinfo(
                "Đã xuất đồ thị",
                "Thư mục:\n%s\n\n"
                "7 ảnh PNG (1 tổng hợp + 6 đồ thị), %d CSV và\n"
                "chi_tieu_danh_gia.csv.\n\n"
                "Ba vật cản lấy từ scenario.json, đúng tâm và bán kính thật."
                % (output, len(datasets))
            )
        except (OSError, ValueError) as exc:
            messagebox.showerror("Lỗi xuất đồ thị", str(exc))

    def clear_plot(self):
        if self.mode in self.AUTO_MODES:
            messagebox.showwarning(
                "Đang chạy", "Hãy hủy và kết thúc AUTO trước khi xóa dữ liệu."
            )
            return
        self.samples.clear()
        self.auto_logs.clear()
        self.auto_paths.clear()
        self.matlab_data.clear()
        self.current_run_log = []
        self.global_path = []
        self.active_goal = None
        self.say("Đã xóa dữ liệu đồ thị. Robot và các vật cản không thay đổi.")

    def save_csv(self):
        directory = Path.home() / "omni4_logs"
        directory.mkdir(parents=True, exist_ok=True)
        filename = directory / (
            "omni4_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv"
        )
        with filename.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.writer(stream)
            writer.writerow(HEADERS)
            writer.writerows(self.samples)
        messagebox.showinfo(
            "Xuất CSV", "Đã lưu %d mẫu:\n%s" % (len(self.samples), filename)
        )

    def ros_tick(self):
        if self._closing:
            return
        try:
            rclpy.spin_once(self, timeout_sec=0.0)
        except Exception as exc:
            self.say("Lỗi đọc sự kiện ROS 2: " + str(exc))
        if self.mode == "MANUAL":
            cmd = Twist()
            cmd.linear.x, cmd.linear.y, cmd.angular.z = (
                float(v.get()) for v in self.sliders
            )
            self.cmd_publisher.publish(cmd)
        self.window.after(50, self.ros_tick)

    def update_graphs(self):
        if self._closing:
            return
        try:
            datasets = self.get_plot_datasets()
            # Thin only live rendering. Export always uses all recorded samples.
            preview = {
                label: rows[::max(1, len(rows) // 350)]
                for label, rows in datasets.items()
            }
            draw_dashboard(
                self.plot_axes, preview, self.scenario,
                self.get_plot_routes(), self.active_goal
            )
            self.canvas.draw_idle()
        except (ValueError, OSError, KeyError) as exc:
            self.say("Lỗi hiển thị đồ thị: " + str(exc))
        self.window.after(650, self.update_graphs)

    def close(self):
        if self.mode in self.AUTO_MODES:
            self.cancel_auto()
            messagebox.showwarning(
                "Đang có tác vụ tự động",
                "Đã yêu cầu hủy Nav2. Hãy chờ HMI hiển thị 'Đã hủy' "
                "rồi đóng cửa sổ, tránh bỏ lại một goal tự động đang chạy."
            )
            return
        if self.mode == "MANUAL":
            self.stop_manual()
        self._closing = True
        self.window.destroy()
        self.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    rclpy.init()
    app = Omni4HMI()
    app.window.mainloop()


if __name__ == "__main__":
    main()
