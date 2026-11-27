#!/usr/bin/env python3
"""UWB 串口探测：看基站0 到底输出什么。
用法: python3 uwb_probe.py [端口] [秒数]
  默认 /dev/ttyUSB0，15 秒
判断:
  - 收到单个字符 F / L / R / S  -> 已经是跟随固件
  - 收到 'm' 'r' 开头的数据帧    -> 还是定位固件（需要改代码重烧）
  - 什么都没有                  -> 接线/波特率/供电问题
"""
import binascii
import sys
import time

try:
    import serial
except ImportError:
    print("缺少 pyserial：pip3 install pyserial")
    sys.exit(1)

port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0

try:
    s = serial.Serial(port, 115200, timeout=0.3)
except Exception as e:
    print(f"打开 {port} 失败: {e}")
    print("可用端口:")
    import glob
    for p in sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyCH341USB*')):
        print("  ", p)
    sys.exit(1)

print(f"监听 {port} @115200，{secs:.0f} 秒。请让标签靠近/远离基站…")
t0 = time.time()
chars = []
raw = b''
while time.time() - t0 < secs:
    data = s.read(128)
    if not data:
        continue
    raw += data
    for b in data:
        c = chr(b)
        if c in 'FLRS':
            chars.append(c)
            print(f"  [{time.time()-t0:5.1f}s] 控制字符: {c}")
print()
print(f"合计 {len(raw)} 字节")
if chars:
    from collections import Counter
    print("  控制字符统计:", dict(Counter(chars)))
    print("  -> 已经是【跟随固件】")
elif raw[:2] in (b'mr', b'rm') or b'mr' in raw[:16]:
    print("  收到 'mr' 定位数据帧 -> 还是【定位固件】，需要改代码重烧跟随固件")
    print("  前 32 字节:", binascii.hexlify(raw[:32]).decode())
else:
    print("  没有识别到已知格式")
    print("  前 32 字节:", binascii.hexlify(raw[:32]).decode())
s.close()
