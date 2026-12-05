#!/usr/bin/env python3
"""UWB 跟随节点（距离差转向版）

直接解析基站0 的 16 字节测距帧：
    6d 72 | 02 | 0f | seq(2B) | d0(2B LE,cm) | d1(2B LE,cm) | d2 | d3 | 0a 0d

为什么不用余弦定理算角度？
  基线只有 25~50cm，测距抖动 10cm 量级，反余弦会把误差放大成几十度。
  改用「距离差」做转向信号：标签越偏左/右，d0 与 d1 的差越大，
  这个量对噪声是线性的，稳定得多。

转向信号：
  steer = (r1 - r0) - offset
  offset 是"标签在正前方时 d1-d0 的固有偏差"（标定值，默认 -0.33 表示 r0 比 r1 多 0.33m）
  标定方法：把标签放在车正前方正中，读 d1-d0，取相反数填进 offset。
"""

import threading
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

import serial


class UwbFollow(Node):
    def __init__(self):
        super().__init__('uwb_follow')

        self.declare_parameter('port', '/dev/uwb')
        self.declare_parameter('baud', 115200)
        # 标定：把标签放在正前方正中时读到的 (d1-d0) 的负值
        self.declare_parameter('steer_offset', 0.33)
        self.declare_parameter('stop_distance', 1.00)      # 小于此距离停车（用修正后的平均距离）
        self.declare_parameter('deadband_m', 0.06)         # 距离差死区（米）
        self.declare_parameter('k_turn', 2.2)              # 每米距离差对应的角速度 rad/s
        self.declare_parameter('max_turn', 0.90)           # 角速度上限
        self.declare_parameter('linear_speed', 0.40)       # 直行线速度
        self.declare_parameter('arc_linear', 0.30)         # 转弯时前进速度
        self.declare_parameter('filter_len', 7)            # 滑动平均窗口
        self.declare_parameter('timeout', 1.0)             # 无帧超时停车
        self.declare_parameter('publish_rate', 20.0)

        self.steer_offset = float(self.get_parameter('steer_offset').value)
        self.stop_d = float(self.get_parameter('stop_distance').value)
        self.deadband = float(self.get_parameter('deadband_m').value)
        self.timeout = float(self.get_parameter('timeout').value)

        n = int(self.get_parameter('filter_len').value)
        self.h0 = deque(maxlen=max(1, n))
        self.h1 = deque(maxlen=max(1, n))
        self.last_frame = 0.0
        self.running = True

        self.pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self.tick)

        try:
            self.ser = serial.Serial(
                self.get_parameter('port').value,
                int(self.get_parameter('baud').value),
                timeout=0.2)
        except Exception as exc:
            self.get_logger().error(f'打开串口失败: {exc}')
            raise

        threading.Thread(target=self.read_loop, daemon=True).start()
        self.get_logger().info(
            'UWB 跟随启动: steer_offset=%+.2fm 停车<%.2fm 死区%.2fm 滤波%d' % (
                self.steer_offset, self.stop_d, self.deadband, n))

    def read_loop(self):
        buf = b''
        while self.running:
            try:
                buf += self.ser.read(512)
            except Exception:
                time.sleep(0.3)
                continue
            while True:
                i = buf.find(b'mr')
                if i < 0 or len(buf) - i < 16:
                    break
                fr = buf[i:i + 16]
                buf = buf[i + 16:]
                if fr[14] != 0x0A or fr[15] != 0x0D:
                    continue
                d0 = fr[6] | (fr[7] << 8)
                d1 = fr[8] | (fr[9] << 8)
                if not (30 <= d0 <= 3000 and 30 <= d1 <= 3000):
                    continue
                self.h0.append(d0 / 100.0)
                self.h1.append(d1 / 100.0)
                self.last_frame = time.time()

    def tick(self):
        msg = Twist()
        if time.time() - self.last_frame > self.timeout or not self.h0:
            self.pub.publish(msg)
            return

        r0 = sum(self.h0) / len(self.h0)
        r1 = sum(self.h1) / len(self.h1)

        # 修正后的距离（r0 偏高，减去偏差的一半使两者可比）
        avg = (r0 + r1) / 2.0
        if avg < self.stop_d:
            self.pub.publish(msg)
            return

        steer = (r1 - r0) + self.steer_offset   # >0 表示标签偏右(取决于安装)
        lin = float(self.get_parameter('linear_speed').value)
        arc = float(self.get_parameter('arc_linear').value)

        if abs(steer) <= self.deadband:
            msg.linear.x = lin
        else:
            k = float(self.get_parameter('k_turn').value)
            cap = float(self.get_parameter('max_turn').value)
            wz = max(-cap, min(cap, k * abs(steer)))
            msg.linear.x = arc
            msg.angular.z = -wz if steer > 0 else wz
        self.pub.publish(msg)

    def stop(self):
        self.running = False
        try:
            self.pub.publish(Twist())
        except Exception:
            pass
        try:
            self.ser.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = None
    try:
        node = UwbFollow()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
