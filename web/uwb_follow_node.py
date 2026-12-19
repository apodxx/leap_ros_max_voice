#!/usr/bin/env python3
"""UWB 跟随：读基站0 串口字符 F/L/R/S -> 发布 /cmd_vel_raw

UWB 跟随套件（BP-TWR-30 / BP50）在跟随模式下，基站0 串口只输出 4 种字符：
    F = 前进   L = 左转   R = 右转   S = 停止
本节点把它转成速度指令，交给 cmd_vel_shaper（限幅 + 符号 + 最小速度补偿）再给主控。

安全设计：
  - 超时停车：超过 timeout 秒没收到任何字符 -> 立即停（防止丢包后一直冲）
  - L/R 走弧线（带前向速度）：本车原地转会打滑，纯转不动
  - /uwb/enable (std_msgs/Bool) 可随时使能/禁用
"""
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

try:
    import serial
except ImportError:
    raise SystemExit('缺少 pyserial: pip3 install pyserial')


class UwbFollow(Node):
    def __init__(self):
        super().__init__('uwb_follow')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('linear_speed', 0.45)    # F 时的线速度
        self.declare_parameter('turn_rate', 0.8)        # L/R 时的角速度 rad/s
        self.declare_parameter('arc_linear', 0.30)      # L/R 时附带的前进速度
        self.declare_parameter('stop_speed', 0.0)
        self.declare_parameter('timeout', 0.6)          # 超时停车（秒）
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('enabled', True)
        self.declare_parameter('smooth', 0.25)   # 0=不平滑 1=完全平滑

        self.port_name = self.get_parameter('port').value
        self.timeout = float(self.get_parameter('timeout').value)
        rate = float(self.get_parameter('publish_rate').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        self.cmd = 'S'
        self.wz_smooth = 0.0
        self.last_turn = None
        self.last_turn_t = 0.0
        self.flip_guard = 0.35   # ??????? L/R ????????
        self.vx_smooth = 0.0
        self.last_rx = 0.0
        self.running = True

        self.pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_subscription(Bool, '/uwb/enable', self.on_enable, 10)
        self.create_timer(1.0 / rate, self.tick)

        try:
            self.ser = serial.Serial(self.port_name,
                                     int(self.get_parameter('baud').value),
                                     timeout=0.2)
        except Exception as exc:
            self.get_logger().error(f'打开串口失败 {self.port_name}: {exc}')
            raise

        threading.Thread(target=self.read_loop, daemon=True).start()
        self.get_logger().info(
            f'UWB 跟随已启动: {self.port_name}  '
            f'F={self.get_parameter("linear_speed").value} m/s  '
            f'L/R={self.get_parameter("turn_rate").value} rad/s  '
            f'超时={self.timeout}s')

    def read_loop(self):
        while self.running:
            try:
                data = self.ser.read(64)
            except Exception as exc:
                self.get_logger().warn(f'串口读取异常: {exc}')
                time.sleep(0.5)
                continue
            if not data:
                continue
            for b in data:
                ch = chr(b)
                if ch in 'FLRS' and ch != self.cmd:
                    self.get_logger().info(f'收到 {ch}')
                if ch in 'FLRS':
                    now_t = time.time()
                    # ??????? L?R ????????????
                    if ch in 'LR' and self.last_turn in ('L', 'R') and ch != self.last_turn \
                            and (now_t - self.last_turn_t) < self.flip_guard:
                        self.last_turn_t = now_t
                        continue
                    if ch in 'LR':
                        self.last_turn = ch
                        self.last_turn_t = now_t
                    self.cmd = ch
                    self.last_rx = now_t

    def on_enable(self, msg):
        self.enabled = bool(msg.data)
        if not self.enabled:
            self.cmd = 'S'
        self.get_logger().info(f'跟随{"使能" if self.enabled else "禁用"}')

    def tick(self):
        if not self.running:
            return
        msg = Twist()
        # 超时或禁用 -> 停
        if (not self.enabled) or (time.time() - self.last_rx > self.timeout):
            self.pub.publish(msg)
            return

        vx = float(self.get_parameter('linear_speed').value)
        wz = float(self.get_parameter('turn_rate').value)
        arc = float(self.get_parameter('arc_linear').value)

        tx = 0.0
        tw = 0.0
        if self.cmd == 'F':
            tx = vx
        elif self.cmd == 'L':
            tx = arc
            tw = wz          # ROS: +z = 逆时针 = 左
        elif self.cmd == 'R':
            tx = arc
            tw = -wz

        # 低通平滑：字符每秒变几次，指令平滑过渡，避免画 S 弯
        # smooth 语义：0=不平滑，1=完全平滑。alpha 才是 EMA 系数（越小越平滑）。
        # 之前把 smooth 直接当 alpha 用，配成 1 就是完全不滤波 → 近处 L/R 乱翻时左右摇摆。
        smooth = max(0.0, min(1.0, float(self.get_parameter('smooth').value)))
        alpha = max(0.05, 1.0 - smooth)

        if self.cmd == 'S':
            # 距离保护停止：立即归零，不平滑
            self.vx_smooth = 0.0
            self.wz_smooth = 0.0
        else:
            self.vx_smooth += alpha * (tx - self.vx_smooth)
            self.wz_smooth += alpha * (tw - self.wz_smooth)
        msg.linear.x = self.vx_smooth
        msg.angular.z = self.wz_smooth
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
