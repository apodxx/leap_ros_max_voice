#!/usr/bin/env python3
"""UWB 跟随节点 v2 —— 状态机版

数据源：基站0 串口输出的 16 字节测距帧
    6d 72 | 02 | 0f | seq(2B) | d0(2B LE,cm) | d1(2B LE,cm) | d2 | d3 | 0a 0d

核心思想
--------
两个基站只有 30cm 基线，角度分辨率有限，所以不能靠"连续 P 控制"，
改用【状态机 + 行为验证】：

  STOP     : 距离够近 -> 停
  ALIGN    : 角度偏差大 -> 原地转向对准（现在原地转是有效的）
  APPROACH : 角度对准 -> 直行靠近
  SEARCH   : 前进时距离持续变大（说明走反了/目标在后方）-> 原地扫描，
             直到距离开始变小 -> 回到 ALIGN

这样既解决了"目标在车后不走"，也不需要高精度角度。
"""

import json
import math
import os
import threading
import time
from collections import deque

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node

STATUS_FILE = '/tmp/uwb_status.json'


class UwbFollowV2(Node):
    def __init__(self):
        super().__init__('uwb_follow_v2')

        # ---- 串口 ----
        self.declare_parameter('port', '/dev/uwb_uart')
        self.declare_parameter('baud', 115200)
        # ---- 标定 ----
        self.declare_parameter('baseline', 0.30)        # 两基站天线间距(米)
        self.declare_parameter('r0_offset', 0.0)        # 基站0 测距偏差补偿(米)
        self.declare_parameter('invert_steer', True)    # 左右换向
        # ---- 距离 ----
        self.declare_parameter('stop_distance', 1.10)   # 小于此距离停下
        self.declare_parameter('resume_margin', 0.20)   # 大于 stop+margin 才重新出发
        self.declare_parameter('max_follow_distance', 3.0)  # 超过此距离认为丢失
        # ---- 速度 ----
        self.declare_parameter('linear_speed', 0.22)    # 直行速度
        self.declare_parameter('align_rate', 0.55)      # 对准时的角速度
        self.declare_parameter('search_rate', 0.50)     # 扫描时的角速度
        self.declare_parameter('k_steer', 0.008)        # 前进时的小幅修正 rad/s per deg
        self.declare_parameter('max_turn', 0.60)
        # ---- 角度 ----
        self.declare_parameter('align_tol_deg', 10.0)   # 对准容差
        self.declare_parameter('max_align_time', 6.0)   # 单次对准最长时间
        # ---- 行为 ----
        self.declare_parameter('lost_gain_m', 0.30)     # 前进中距离涨这么多 -> 判定走反
        self.declare_parameter('lost_window_s', 2.0)    # 判定窗口
        self.declare_parameter('search_timeout_s', 12.0)  # 扫描最长时间
        self.declare_parameter('filter_len', 10)        # 距离滑动平均帧数
        self.declare_parameter('timeout', 1.5)          # 无帧超时
        self.declare_parameter('publish_rate', 20.0)

        g = lambda k: self.get_parameter(k).value
        self.baseline = float(g('baseline'))
        self.r0_offset = float(g('r0_offset'))
        self.invert = bool(g('invert_steer'))
        self.stop_d = float(g('stop_distance'))
        self.resume = self.stop_d + float(g('resume_margin'))
        self.max_d = float(g('max_follow_distance'))
        self.v_lin = float(g('linear_speed'))
        self.align_rate = float(g('align_rate'))
        self.search_rate = float(g('search_rate'))
        self.k_steer = float(g('k_steer'))
        self.max_turn = float(g('max_turn'))
        self.align_tol = float(g('align_tol_deg'))
        self.max_align_t = float(g('max_align_time'))
        self.lost_gain = float(g('lost_gain_m'))
        self.lost_win = float(g('lost_window_s'))
        self.search_timeout = float(g('search_timeout_s'))
        self.timeout = float(g('timeout'))

        n = max(1, int(g('filter_len')))
        self.h0 = deque(maxlen=n)
        self.h1 = deque(maxlen=n)

        self.state = 'STOP'
        self.state_since = time.time()
        self.turn_dir = 1.0       # 扫描方向
        self.dist_hist = deque()  # (t, avg)
        self.search_max = 0.0
        self.last_frame = 0.0
        self.cur = (0.0, 0.0)
        self.theta = 0.0
        self.avg = 0.0
        self.running = True

        self.pub = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.create_timer(1.0 / float(g('publish_rate')), self.tick)

        self.ser = serial.Serial(str(g('port')), int(g('baud')), timeout=0.2)
        threading.Thread(target=self.read_loop, daemon=True).start()
        threading.Thread(target=self.status_loop, daemon=True).start()

        self.get_logger().info(
            'UWB 跟随 v2 启动: %s 基线%.2fm 停车<%.2fm 对准容差%.0f°' % (
                g('port'), self.baseline, self.stop_d, self.align_tol))

    # ---------------- 串口 ----------------
    def read_loop(self):
        buf = b''
        while self.running:
            try:
                chunk = self.ser.read(256)
            except Exception:
                time.sleep(0.3)
                continue
            if not chunk:
                continue
            buf += chunk
            while True:
                i = buf.find(b'mr')
                if i < 0 or len(buf) - i < 16:
                    if len(buf) > 4096:
                        buf = buf[-64:]
                    break
                fr = buf[i:i + 16]
                buf = buf[i + 16:]
                if fr[14] != 0x0A or fr[15] != 0x0D:
                    continue
                d0 = fr[6] | (fr[7] << 8)
                d1 = fr[8] | (fr[9] << 8)
                if not (5 <= d0 <= 3000 and 5 <= d1 <= 3000):
                    continue
                self.h0.append(d0 / 100.0)
                self.h1.append(d1 / 100.0)
                self.last_frame = time.time()

    # ---------------- 工具 ----------------
    def set_state(self, st):
        if st != self.state:
            self.state = st
            self.state_since = time.time()
            self.get_logger().info('状态 -> %s' % st)

    def emit(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self.pub.publish(msg)
        self.cur = (float(vx), float(wz))

    def status_loop(self):
        while self.running:
            try:
                data = {
                    'ts': time.time(),
                    'state': self.state,
                    'd0': round(sum(self.h0) / len(self.h0), 3) if self.h0 else 0.0,
                    'd1': round(sum(self.h1) / len(self.h1), 3) if self.h1 else 0.0,
                    'avg': round(self.avg, 3),
                    'theta': round(self.theta, 1),
                    'age': round(time.time() - self.last_frame, 2) if self.last_frame else 999.0,
                    'vx': round(self.cur[0], 3),
                    'wz': round(self.cur[1], 3),
                    'deadband': self.align_tol,
                    'stop': self.stop_d,
                    'invert': self.invert,
                    'offset': self.r0_offset,
                }
                tmp = STATUS_FILE + '.tmp'
                with open(tmp, 'w') as f:
                    json.dump(data, f)
                os.replace(tmp, STATUS_FILE)
            except Exception:
                pass
            time.sleep(0.2)

    # ---------------- 主循环 ----------------
    def tick(self):
        now = time.time()
        # 无数据 -> 停车
        if not self.h0 or now - self.last_frame > self.timeout:
            self.set_state('STOP')
            self.emit(0.0, 0.0)
            return

        r0 = sum(self.h0) / len(self.h0) - self.r0_offset
        r1 = sum(self.h1) / len(self.h1)
        avg = (r0 + r1) / 2.0
        sin_th = max(-1.0, min(1.0, (r1 - r0) / max(0.05, self.baseline)))
        theta = math.degrees(math.asin(sin_th))
        if self.invert:
            theta = -theta
        self.theta = theta
        self.avg = avg

        # 距离历史
        self.dist_hist.append((now, avg))
        while self.dist_hist and now - self.dist_hist[0][0] > self.lost_win:
            self.dist_hist.popleft()
        trend = 0.0
        if len(self.dist_hist) > 3:
            trend = avg - self.dist_hist[0][1]   # 正 = 变远

        align_wz = math.copysign(min(self.align_rate, self.max_turn), -1.0 if theta > 0 else 1.0)

        # ---------- STOP ----------
        if self.state == 'STOP':
            if avg < self.stop_d:
                self.emit(0.0, 0.0)
                return
            if avg >= self.resume:
                self.set_state('ALIGN')

        # ---------- ALIGN ----------
        if self.state == 'ALIGN':
            if avg < self.stop_d:
                self.set_state('STOP')
                self.emit(0.0, 0.0)
                return
            if abs(theta) <= self.align_tol:
                self.set_state('APPROACH')
            elif now - self.state_since > self.max_align_t:
                self.set_state('APPROACH')   # 转太久也别僵着，先走
            else:
                self.emit(0.0, align_wz)
                return

        # ---------- APPROACH ----------
        if self.state == 'APPROACH':
            if avg < self.stop_d:
                self.set_state('STOP')
                self.emit(0.0, 0.0)
                return
            # 走反了：前进中距离持续变大
            if trend > self.lost_gain and avg > self.stop_d + 0.1:
                self.get_logger().info('距离持续变大 (+%.2fm) -> 目标可能在后方，开始扫描' % trend)
                self.set_state('SEARCH')
                self.turn_dir = 1.0 if theta >= 0 else -1.0
                self.search_max = avg
                self.emit(0.0, 0.0)
                return
            if avg > self.max_d:
                self.set_state('SEARCH')
                self.turn_dir = 1.0 if theta >= 0 else -1.0
                self.search_max = avg
                self.emit(0.0, 0.0)
                return
            # 前进 + 小幅比例修正
            wz = max(-self.max_turn, min(self.max_turn, self.k_steer * theta))
            self.emit(self.v_lin, wz)
            return

        # ---------- SEARCH ----------
        if self.state == 'SEARCH':
            if avg < self.stop_d:
                self.set_state('STOP')
                self.emit(0.0, 0.0)
                return
            # 距离开始变小 -> 找到方向
            if avg < self.search_max - 0.15:
                self.get_logger().info('扫描中距离下降 (%.2f -> %.2f) -> 已找到目标方向' % (self.search_max, avg))
                self.set_state('ALIGN')
                self.emit(0.0, 0.0)
                return
            if now - self.state_since > self.search_timeout:
                self.set_state('APPROACH')     # 扫太久，先直行试试
                return
            self.search_max = max(self.search_max, avg)
            self.emit(0.0, self.search_rate * self.turn_dir)
            return

        # 兜底
        self.emit(0.0, 0.0)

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
        node = UwbFollowV2()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
