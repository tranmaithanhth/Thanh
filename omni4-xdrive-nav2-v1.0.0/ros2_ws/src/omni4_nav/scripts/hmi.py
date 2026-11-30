#!/usr/bin/env python3
"""Omni4 MATLAB-style HMI: manual vx/vy/wz, live XY and speeds, CSV export.

Do not enable MANUAL while a Nav2 FollowPath goal is running. There must only
be one publisher controlling /cmd_vel at a time. STOP MANUAL sends zero once.
"""
import csv
import math
from collections import deque
from datetime import datetime
from pathlib import Path
from time import monotonic
import tkinter as tk
from tkinter import ttk, messagebox

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg


class HMI(Node):
    def __init__(self):
        super().__init__('omni4_hmi')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.t0 = monotonic()
        self.samples = deque(maxlen=4000)
        self.manual = False
        self.window = tk.Tk()
        self.window.title('OMNI4 X-drive — MATLAB-style HMI')
        self.window.geometry('1070x730')
        ttk.Label(self.window, text='Robot di động 4 bánh omni | Giám sát và điều khiển',
                  font=('Arial', 15, 'bold')).pack(pady=8)
        ttk.Label(self.window,text='LƯU Ý: Tắt MANUAL khi đang chạy Nav2 DWB / OmniTEB').pack()
        self.slider = []
        for label, limit in [('vx — tiến/lùi (m/s)',.85),
                             ('vy — sang trái/phải (m/s)',.85),
                             ('wz — quay (rad/s)',1.2)]:
            row = ttk.Frame(self.window); row.pack(fill='x',padx=14,pady=3)
            ttk.Label(row,text=label,width=33).pack(side='left')
            v = tk.DoubleVar(value=0.0)
            tk.Scale(row,from_=-limit,to=limit,resolution=.05,orient='horizontal',
                     variable=v,length=700).pack(side='left',fill='x',expand=True)
            self.slider.append(v)
        row = ttk.Frame(self.window);row.pack(fill='x',padx=14,pady=8)
        ttk.Button(row,text='BẬT MANUAL',command=self.enable).pack(side='left',padx=4)
        ttk.Button(row,text='DỪNG MANUAL',command=self.disable).pack(side='left',padx=4)
        ttk.Button(row,text='XUẤT CSV',command=self.save).pack(side='left',padx=4)
        self.status=tk.StringVar(value='MONITOR — chưa có odometry')
        ttk.Label(row,textvariable=self.status).pack(side='left',padx=12)
        self.fig=Figure(figsize=(10.1,4.3),dpi=98)
        self.ax_xy=self.fig.add_subplot(121)
        self.ax_v=self.fig.add_subplot(122)
        self.canvas=FigureCanvasTkAgg(self.fig,master=self.window)
        self.canvas.get_tk_widget().pack(fill='both',expand=True,padx=10,pady=7)
        self.window.protocol('WM_DELETE_WINDOW',self.close)
        self.window.after(70,self.tick)

    def on_odom(self,msg):
        p=msg.pose.pose.position
        q=msg.pose.pose.orientation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),
                       1-2*(q.y*q.y+q.z*q.z))
        v=msg.twist.twist
        self.samples.append((monotonic()-self.t0,p.x,p.y,yaw,
                             v.linear.x,v.linear.y,v.angular.z))

    def enable(self):
        if messagebox.askyesno('Điều khiển an toàn',
             'Chỉ tiếp tục khi KHÔNG có Nav2 FollowPath đang chạy. Bật MANUAL?'):
            self.manual=True

    def disable(self):
        self.manual=False
        for v in self.slider:v.set(0.0)
        self.pub.publish(Twist())

    def save(self):
        directory=Path.home()/'omni4_logs'
        directory.mkdir(exist_ok=True)
        file=directory/('omni4_'+datetime.now().strftime('%Y%m%d_%H%M%S')+'.csv')
        with file.open('w',newline='',encoding='utf-8') as stream:
            writer=csv.writer(stream)
            writer.writerow(['t_s','x_m','y_m','yaw_rad','vx_m_s','vy_m_s','wz_rad_s'])
            writer.writerows(self.samples)
        messagebox.showinfo('Lưu CSV',str(file))

    def tick(self):
        rclpy.spin_once(self,timeout_sec=0.0)
        if self.manual:
            cmd=Twist()
            cmd.linear.x=self.slider[0].get()
            cmd.linear.y=self.slider[1].get()
            cmd.angular.z=self.slider[2].get()
            self.pub.publish(cmd)
        rows=list(self.samples)
        self.ax_xy.clear();self.ax_v.clear()
        self.ax_xy.set_title('Quỹ đạo X–Y');self.ax_xy.set_xlabel('x (m)')
        self.ax_xy.set_ylabel('y (m)');self.ax_xy.grid(True)
        self.ax_xy.set_aspect('equal',adjustable='datalim')
        if rows:
            self.ax_xy.plot([x[1] for x in rows],[x[2] for x in rows])
            view=rows[-350:]
            for idx,name in [(4,'vx'),(5,'vy'),(6,'wz')]:
                self.ax_v.plot([x[0] for x in view],[x[idx] for x in view],label=name)
            self.ax_v.legend(loc='upper left')
            last=rows[-1]
            self.status.set(('%s | x %.2f m, y %.2f m | vx %.2f, vy %.2f, wz %.2f')%
                ('MANUAL' if self.manual else 'MONITOR',last[1],last[2],last[4],last[5],last[6]))
        self.ax_v.set_title('Vận tốc thân');self.ax_v.set_xlabel('t (s)')
        self.ax_v.grid(True);self.fig.tight_layout();self.canvas.draw_idle()
        self.window.after(250,self.tick)

    def close(self):
        if self.manual:self.disable()
        self.window.destroy()
        self.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    rclpy.init()
    HMI().window.mainloop()
