#!/usr/bin/env python3
"""一键启动可视化链路，结构参考 engineer/display.launch.py（rsp + rviz2），
区别只是不启动 joint_state_publisher_gui —— /joint_states 改由 moveit_planning 发布。

启动顺序：
  1. 先杀掉 joint_state_publisher(_gui)，它就是 RViz 里拖滑块的来源；
  2. robot_state_publisher   （/joint_states → TF）
  3. rviz2 -d config/visualize.rviz（RobotModel + VisionPillar）
  4. moveit_planning         （串口反馈 → /joint_states，视觉 → /vision_pillar）

不需要提前 source，脚本自己会 source /opt/ros/humble 和工作区 install。
用法：python3 src/engineer_moveit2/scripts/start_all.py
"""

import os
import signal
import subprocess
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../.."))
RVIZ_CFG = "src/engineer_moveit2/config/visualize.rviz"

PROCS = []


def spawn(cmd):
    """cmd 为 shell 命令串；在 source 过环境的新 shell 里启动"""
    print("[启动] " + cmd)
    p = subprocess.Popen(
        ["bash", "-c",
         "source /opt/ros/humble/setup.bash && source install/setup.bash && exec " + cmd],
        cwd=ROOT)
    PROCS.append(p)
    return p


def kill_joint_state_publisher():
    """滑块发布者会和本节点同时发 /joint_states，必须先关掉"""
    subprocess.run(["pkill", "-f", "joint_state_publisher"], check=False)
    time.sleep(0.3)
    print("[已关闭] joint_state_publisher，/joint_states 只由 moveit_planning 发布")


def main():
    for path in ("install/setup.bash", RVIZ_CFG):
        if not os.path.exists(os.path.join(ROOT, path)):
            sys.exit("缺少 %s，请先 colcon build 或确认路径" % path)

    kill_joint_state_publisher()

    spawn("ros2 launch engineer_moveit2 rsp.launch.py")
    spawn("ros2 run rviz2 rviz2 -d %s" % RVIZ_CFG)
    time.sleep(1.0)  # 等 TF 树起来再启控制节点
    spawn("ros2 run engineer_moveit2 moveit_planning")

    print("已全部启动，Ctrl-C 结束")
    try:
        while True:
            if any(p.poll() is not None for p in PROCS):
                print("[退出] 有进程意外结束，一并关闭其余进程")
                break
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，正在关闭...")
    finally:
        for p in PROCS:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in PROCS:
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
        print("已全部退出")


if __name__ == "__main__":
    main()
