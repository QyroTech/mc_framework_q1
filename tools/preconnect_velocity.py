#!/usr/bin/env python3
"""
预建立 DDS 连接的速度话题控制工具（含键盘遥控）。

问题：当 `ros2 topic pub` 在行走过程中启动时，DDS 发现过程会导致 mc_core_q1
的 publish() 调用出现 100-300ms 的锁竞争。

解决方案：在 mc_core_q1 开始行走**之前**启动本脚本。它会在站起阶段创建
ROS2 节点并建立 DDS 连接，这样行走开始时连接已经稳定。

键盘控制：
  w/W     - 前进 (forward_velocity: 0.3)
  s/S     - 后退 (forward_velocity: -0.3)
  a/A     - 左转 (angular_velocity: 0.3)
  d/D     - 右转 (angular_velocity: -0.3)
  q/Q     - 原地左旋 (angular_velocity: 0.5)
  e/E     - 原地右旋 (angular_velocity: -0.5)
  x/X     - 左平移 (lateral_velocity: 0.2)
  c/C     - 右平移 (lateral_velocity: -0.2)
  Space   - 停止 (所有速度 = 0)
  Ctrl+C  - 退出

用法：
  # 在站起阶段启动（mc_core_q1 收到行走命令之前）
  ./tools/preconnect_velocity.py

  # 或指定自定义话题名
  ./tools/preconnect_velocity.py --topic /aima/mc/locomotion/velocity
"""

import argparse
import time
import sys
import threading

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
except ImportError:
    print("错误：rclpy 不可用。请先 source ROS2 环境：")
    print("  source /opt/ros/humble/setup.bash")
    sys.exit(1)

try:
    from aimdk_msgs.msg import McLocomotionVelocity
except ImportError:
    print("错误：aimdk_msgs 不可用。请先编译并 source 工作空间：")
    print("  cd <项目根目录>   # 即 setup.py 所在目录")
    print("  ./build.sh      # 自动编译 aimdk_msgs")
    print("  source install/setup.bash")
    sys.exit(1)


# 运动预设
MOVEMENTS = {
    'forward': {'fwd': 0.3, 'lat': 0.0, 'ang': 0.0, 'desc': '前进'},
    'backward': {'fwd': -0.3, 'lat': 0.0, 'ang': 0.0, 'desc': '后退'},
    'left_turn': {'fwd': 0.2, 'lat': 0.0, 'ang': 0.3, 'desc': '左转'},
    'right_turn': {'fwd': 0.2, 'lat': 0.0, 'ang': -0.3, 'desc': '右转'},
    'left_spin': {'fwd': 0.0, 'lat': 0.0, 'ang': 0.5, 'desc': '原地左旋'},
    'right_spin': {'fwd': 0.0, 'lat': 0.0, 'ang': -0.5, 'desc': '原地右旋'},
    'lateral_left': {'fwd': 0.0, 'lat': 0.2, 'ang': 0.0, 'desc': '左平移'},
    'lateral_right': {'fwd': 0.0, 'lat': -0.2, 'ang': 0.0, 'desc': '右平移'},
    'stop': {'fwd': 0.0, 'lat': 0.0, 'ang': 0.0, 'desc': '停止'},
}


class VelocityPreconnector(Node):
    def __init__(self, topic_name, rate_hz):
        super().__init__('velocity_preconnector')

        # 匹配 mc_core_q1 的 QoS 配置
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.publisher = self.create_publisher(
            McLocomotionVelocity,
            topic_name,
            qos
        )

        self.msg = McLocomotionVelocity()
        self.msg.forward_velocity = 0.0
        self.msg.lateral_velocity = 0.0
        self.msg.angular_velocity = 0.0

        self.rate_hz = rate_hz
        self.period_sec = 1.0 / rate_hz

        # 当前运动模式（线程安全）
        self.current_movement = 'stop'
        self.movement_lock = threading.Lock()

        self.get_logger().info(
            f'速度预连接已启动：话题={topic_name}，频率={rate_hz}Hz'
        )
        self.get_logger().info('DDS 连接将在约 2-3 秒内稳定...')

    def set_movement(self, movement_name):
        """更新当前运动模式（线程安全）"""
        if movement_name not in MOVEMENTS:
            return

        with self.movement_lock:
            self.current_movement = movement_name
            params = MOVEMENTS[movement_name]
            self.msg.forward_velocity = params['fwd']
            self.msg.lateral_velocity = params['lat']
            self.msg.angular_velocity = params['ang']

        self.get_logger().info(
            f'Movement: {params["desc"]} | '
            f'fwd={params["fwd"]:.2f}, lat={params["lat"]:.2f}, ang={params["ang"]:.2f}'
        )

    def run(self):
        next_time = time.monotonic()
        publish_count = 0

        self.print_controls()

        # Start keyboard listener thread
        keyboard_thread = threading.Thread(target=self.keyboard_listener, daemon=True)
        keyboard_thread.start()

        while rclpy.ok():
            next_time += self.period_sec

            # 发布当前速度命令（线程安全）
            with self.movement_lock:
                self.publisher.publish(self.msg)
            publish_count += 1

            # 记录进度
            if publish_count == 1:
                self.get_logger().info('首次发布 - DDS 连接已建立')
            elif publish_count % (self.rate_hz * 10) == 0:
                with self.movement_lock:
                    current = self.current_movement
                self.get_logger().info(
                    f'已发布 {publish_count} 条消息 ({publish_count / self.rate_hz:.1f}s) | '
                    f'当前：{MOVEMENTS[current]["desc"]}'
                )

            # 等待到下一个调度时间点
            sleep_time = next_time - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)
            else:
                # 超时：重置计时
                next_time = time.monotonic()

    def print_controls(self):
        """打印键盘控制帮助"""
        print("\n" + "=" * 60)
        print("速度控制 - 键盘命令")
        print("=" * 60)
        print("  w/W     - 前进          (fwd=0.3)")
        print("  s/S     - 后退          (fwd=-0.3)")
        print("  a/A     - 左转          (fwd=0.2, ang=0.3)")
        print("  d/D     - 右转          (fwd=0.2, ang=-0.3)")
        print("  q/Q     - 原地左旋       (ang=0.5)")
        print("  e/E     - 原地右旋       (ang=-0.5)")
        print("  x/X     - 左平移         (lat=0.2)")
        print("  c/C     - 右平移         (lat=-0.2)")
        print("  Space   - 停止           (all=0)")
        print("  Ctrl+C  - 退出")
        print("=" * 60)
        print("\n按键控制（无回显）:\n")

    def keyboard_listener(self):
        """监听键盘输入并更新运动"""
        try:
            import termios
            import tty

            # 设置终端为 raw 模式（无回显，无行缓冲）
            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)
            try:
                tty.setraw(fd)

                while rclpy.ok():
                    try:
                        ch = sys.stdin.read(1)

                        if ch == '\x03':  # Ctrl+C
                            break
                        elif ch == 'w' or ch == 'W':
                            self.set_movement('forward')
                        elif ch == 's' or ch == 'S':
                            self.set_movement('backward')
                        elif ch == 'a' or ch == 'A':
                            self.set_movement('left_turn')
                        elif ch == 'd' or ch == 'D':
                            self.set_movement('right_turn')
                        elif ch == 'q' or ch == 'Q':
                            self.set_movement('left_spin')
                        elif ch == 'e' or ch == 'E':
                            self.set_movement('right_spin')
                        elif ch == 'x' or ch == 'X':
                            self.set_movement('lateral_left')
                        elif ch == 'c' or ch == 'C':
                            self.set_movement('lateral_right')
                        elif ch == ' ':
                            self.set_movement('stop')

                    except Exception as e:
                        break

            finally:
                # 恢复终端设置
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

        except ImportError:
            # termios 不可用（Windows），使用简单输入
            print("提示：运行在非 raw 模式（Windows），每次按键后请按 Enter。")
            while rclpy.ok():
                try:
                    ch = input().strip()
                    if ch.lower() == 'w':
                        self.set_movement('forward')
                    elif ch.lower() == 's':
                        self.set_movement('backward')
                    elif ch.lower() == 'a':
                        self.set_movement('left_turn')
                    elif ch.lower() == 'd':
                        self.set_movement('right_turn')
                    elif ch.lower() == 'q':
                        self.set_movement('left_spin')
                    elif ch.lower() == 'e':
                        self.set_movement('right_spin')
                    elif ch.lower() == 'x':
                        self.set_movement('lateral_left')
                    elif ch.lower() == 'c':
                        self.set_movement('lateral_right')
                    elif ch == '':
                        self.set_movement('stop')
                except EOFError:
                    break


def main():
    parser = argparse.ArgumentParser(
        description='预建立 DDS 连接（带键盘控制）'
    )
    parser.add_argument(
        '--topic',
        type=str,
        default='/aima/mc/locomotion/velocity',
        help='速度命令话题名（默认：/aima/mc/locomotion/velocity）'
    )
    parser.add_argument(
        '--rate',
        type=float,
        default=10.0,
        help='发布频率（Hz，默认：10.0）'
    )
    args = parser.parse_args()

    rclpy.init()

    try:
        node = VelocityPreconnector(args.topic, args.rate)
        node.run()
    except KeyboardInterrupt:
        print('\n正在停止速度预连接...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
