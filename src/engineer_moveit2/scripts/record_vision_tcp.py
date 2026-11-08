#!/usr/bin/env python3
"""记录「视觉算出的 TCP 目标」与「人工示教到的 TCP 位姿」的每一对数据。

数据来源：/rosout 上 moveit_planning 节点的日志，不依赖节点怎么启动：
  步骤1 接近: 插入点=(...) TCP目标=(x, y, z) rpy=(r, p, y) rad ...   → 视觉目标
  TCP 位姿: xyz=(x, y, z) m, rpy=(r, p, y) rad                      → 当前实际 TCP（约 1Hz）

用法（另开一个终端）：
  python3 record_vision_tcp.py [输出.csv]
  收到 0x01 后，手动把臂示教到目标位姿，然后按一次回车 → 记一行；Ctrl-C 退出。
"""

import csv
import os
import re
import select
import sys
import time

import rclpy
from rcl_interfaces.msg import Log
from rclpy.node import Node

# 视觉目标：只取 0x01 打印的那行
TARGET_RE = re.compile(
    r"步骤1 接近:.*TCP目标=\(([-\d.]+), ([-\d.]+), ([-\d.]+)\).*"
    r"rpy=\(([-\d.]+), ([-\d.]+), ([-\d.]+)\)")
# 当前实际 TCP，由串口反馈 FK 后每秒打印一次
TCP_RE = re.compile(
    r"TCP 位姿: xyz=\(([-\d.]+), ([-\d.]+), ([-\d.]+)\).*"
    r"rpy=\(([-\d.]+), ([-\d.]+), ([-\d.]+)\)")


class Recorder(Node):
    def __init__(self, path):
        super().__init__("vision_tcp_recorder")
        self.target = None  # 最近一次视觉目标 (x, y, z, r, p, y, 时间)
        self.tcp = None     # 最近一次 TCP 反馈 (x, y, z, r, p, y, 时间)
        self.count = 0

        new_file = not os.path.exists(path) or os.path.getsize(path) == 0
        self.fp = open(path, "a", newline="")
        self.writer = csv.writer(self.fp)
        if new_file:
            self.writer.writerow([
                "target_time", "tx", "ty", "tz", "troll", "tpitch", "tyaw",
                "taught_time", "tx_tcp", "ty_tcp", "tz_tcp", "troll_tcp", "tpitch_tcp", "tyaw_tcp",
                "dx_mm", "dy_mm", "dz_mm"])
            self.fp.flush()

        self.create_subscription(Log, "/rosout", self.on_log, 100)

    def on_log(self, msg):
        if msg.name != "moveit_planning":
            return
        text = msg.msg

        m = TARGET_RE.search(text)
        if m:
            self.target = tuple(float(v) for v in m.groups()) + (time.time(),)
            print("\n[新目标] 视觉 TCP目标=(%.3f, %.3f, %.3f) m rpy=(%.4f, %.4f, %.4f) rad"
                  % self.target[:6])
            return

        m = TCP_RE.search(text)
        if m:
            self.tcp = tuple(float(v) for v in m.groups()) + (time.time(),)

    def snapshot(self):
        """把当前视觉目标和最新 TCP 反馈写成一行"""
        if self.target is None:
            print("还没有收到视觉目标（0x01），忽略")
            return
        if self.tcp is None:
            print("还没有收到 TCP 反馈，忽略")
            return

        age = time.time() - self.tcp[6]
        dx = (self.tcp[0] - self.target[0]) * 1000.0
        dy = (self.tcp[1] - self.target[1]) * 1000.0
        dz = (self.tcp[2] - self.target[2]) * 1000.0

        self.writer.writerow([
            time.strftime("%H:%M:%S", time.localtime(self.target[6])),
            "%.4f" % self.target[0], "%.4f" % self.target[1], "%.4f" % self.target[2],
            "%.4f" % self.target[3], "%.4f" % self.target[4], "%.4f" % self.target[5],
            time.strftime("%H:%M:%S", time.localtime(self.tcp[6])),
            "%.4f" % self.tcp[0], "%.4f" % self.tcp[1], "%.4f" % self.tcp[2],
            "%.4f" % self.tcp[3], "%.4f" % self.tcp[4], "%.4f" % self.tcp[5],
            "%.2f" % dx, "%.2f" % dy, "%.2f" % dz])
        self.fp.flush()
        self.count += 1

        print("[记录 %d] 视觉目标 = (%.3f, %.3f, %.3f) m  rpy = (%.4f, %.4f, %.4f) rad"
              % (self.count, self.target[0], self.target[1], self.target[2],
                 self.target[3], self.target[4], self.target[5]))
        print("示教位姿 = (%.3f, %.3f, %.3f) m  rpy = (%.4f, %.4f, %.4f) rad  (延迟 %.2f s)"
              % (self.tcp[0], self.tcp[1], self.tcp[2],
                 self.tcp[3], self.tcp[4], self.tcp[5], age))
        print("偏差 = (%.1f, %.1f, %.1f) mm" % (dx, dy, dz))


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else "vision_tcp_pairs.csv"
    rclpy.init()
    node = Recorder(path)
    print("输出文件: %s" % os.path.abspath(path))
    print("收到 0x01 后手动示教到目标位姿，按回车记录一对；Ctrl-C 退出")

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if select.select([sys.stdin], [], [], 0)[0]:
                if not sys.stdin.readline():   # EOF
                    break
                node.snapshot()
    except KeyboardInterrupt:
        pass
    finally:
        node.fp.close()
        node.destroy_node()
        rclpy.shutdown()
        print("\n共记录 %d 对，已写入 %s" % (node.count, os.path.abspath(path)))


if __name__ == "__main__":
    main()
