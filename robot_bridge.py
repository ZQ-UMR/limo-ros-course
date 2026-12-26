# -*- coding: utf-8 -*-
"""ROS subscriptions and publisher arbitration. This module never publishes velocity."""
import math, os, time, threading
from xmlrpc.client import ServerProxy, Transport
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from limo_base.msg import LimoStatus
from std_msgs.msg import String
import json
from run_final import yaw


class ShortTransport(Transport):
    def make_connection(self, host):
        c = super().make_connection(host)
        c.timeout = 1.5
        return c


def master(method, *args):
    with ServerProxy(
        os.environ.get("ROS_MASTER_URI", "http://localhost:11311"),
        transport=ShortTransport(),
    ) as proxy:
        return getattr(proxy, method)("/final_fast_web", *args)


class Bridge:
    def __init__(self, app):
        self.app = app
        self.data = {}
        self.pose_time = 0
        self.data_lock = threading.RLock()
        rospy.init_node("final_fast_web", disable_signals=True)
        self.subs = [
            rospy.Subscriber("/odom", Odometry, self.store, "odom", queue_size=1),
            rospy.Subscriber("/imu", Imu, self.store, "imu", queue_size=1),
            rospy.Subscriber(
                "/limo_status", LimoStatus, self.store, "status", queue_size=1
            ),
            rospy.Subscriber(
                "/final_fast/telemetry", String, self.telemetry, queue_size=3
            ),
        ]

    def store(self, msg, key):
        with self.data_lock:
            self.data[key] = (time.monotonic(), msg)

    def telemetry(self, msg):
        try:
            value = json.loads(msg.data)
        except ValueError:
            return
        with self.app.lock:
            self.app.telemetry = value
            self.pose_time = time.monotonic()

    def sensor_summary(self):
        result = {
            key + "_age_s": time.monotonic() - v[0] for key, v in self.data.items()
        }
        if "status" in self.data:
            s = self.data["status"][1]
            result.update(
                battery_voltage=s.battery_voltage,
                motion_mode=s.motion_mode,
                error_code=s.error_code,
                control_mode=s.control_mode,
            )
        return result

    def publishers(self):
        reply = master("getSystemState")
        if reply[0] != 1:
            raise RuntimeError("ROS Master查询失败")
        return sorted(
            set(n for topic, names in reply[2][0] if topic == "/cmd_vel" for n in names)
        )

    def check(self):
        for key, ttl in [("odom", 0.4), ("imu", 0.4), ("status", 1.2)]:
            if key not in self.data or time.monotonic() - self.data[key][0] > ttl:
                raise RuntimeError("未收到有效传感器数据：" + key)
        s = self.data["status"][1]
        v = self.data["odom"][1].twist.twist
        if s.motion_mode != 0 or s.control_mode != 1 or s.error_code or s.vehicle_state:
            raise RuntimeError("需要普通轮差速模式0、指令控制、底盘故障码0")
        if rospy.get_param("/limo_base_node/use_mcnamu", False):
            raise RuntimeError("请关闭强制麦轮覆盖，检查原生差速模式")
        if not all(math.isfinite(x) for x in [v.linear.x, v.linear.y, v.angular.z]):
            raise RuntimeError("速度反馈无效")
        if math.hypot(v.linear.x, v.linear.y) > 0.006 or abs(v.angular.z) > 0.02:
            raise RuntimeError("小车尚未停稳")
        yaw(self.data["imu"][1].orientation)
        if self.publishers():
            raise RuntimeError("存在其他cmd_vel发布者")
