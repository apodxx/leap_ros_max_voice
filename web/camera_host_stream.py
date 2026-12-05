#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 Astra 相机的 ROS 图像发布成 MJPEG，供网页中控台直接显示。

    GET /stream             默认**带实时检测框**（?detect=0 关闭）
    GET /snapshot.jpg       单帧（?detect=1 带框），会等一帧新的，最多 2 秒
    GET /health             状态

检测由本机 YOLO 服务（127.0.0.1:8090）异步做，约 6~7 Hz 更新框，
画面照常 15 fps 输出。没有人在看时不做任何编码/检测。

启动（需要先 source ROS 环境）：
    python3 camera_host_stream.py --port 8081
"""
import argparse
import json
import os
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from PIL import Image, ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image as RosImage

LATEST = {"jpg": None, "raw": None, "stamp": 0.0}
USE = {"streams": 0, "annotate": 0, "snapshot": 0.0, "snapshot_detect": 0.0}
DET = {"objects": [], "stamp": 0.0, "size": (0, 0)}
LOCK = threading.Lock()
IDLE_SKIP_SEC = 10.0
DETECT_URL = os.environ.get("DETECT_URL", "http://127.0.0.1:8090/detect")
DETECT_PERIOD = float(os.environ.get("DETECT_PERIOD", "0.15"))
DET_KEEP_SEC = 1.0

FONT_CANDIDATES = [
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
]
FONT = None
for _p in FONT_CANDIDATES:
    if os.path.exists(_p):
        try:
            FONT = ImageFont.truetype(_p, 16)
            break
        except Exception:
            pass
CHIPS = {}
COLORS = [(0, 200, 0), (0, 160, 255), (255, 128, 0), (255, 0, 200), (0, 255, 255), (200, 0, 255)]


def is_active():
    return USE["streams"] > 0 or (time.time() - USE["snapshot"]) < IDLE_SKIP_SEC


def want_detect():
    return USE["annotate"] > 0 or (time.time() - USE["snapshot_detect"]) < 3.0


def chip_for(text):
    chip = CHIPS.get(text)
    if chip is not None:
        return chip
    if FONT is None:
        return None
    bbox = FONT.getbbox(text)
    w, h = bbox[2] - bbox[0] + 10, bbox[3] - bbox[1] + 8
    img = Image.new("RGBA", (w, h), (0, 0, 0, 175))
    ImageDraw.Draw(img).text((5, 3 - bbox[1]), text, font=FONT, fill=(255, 255, 255, 255))
    chip = cv2.cvtColor(np.array(img), cv2.COLOR_RGBA2BGRA)
    CHIPS[text] = chip
    return chip


def paste_chip(frame, chip, x, y):
    h, w = chip.shape[:2]
    H, W = frame.shape[:2]
    x = max(0, min(int(x), W - w))
    y = max(0, min(int(y), H - h))
    roi = frame[y:y + h, x:x + w]
    alpha = chip[:, :, 3:4].astype(np.float32) / 255.0
    roi[:] = (chip[:, :, :3].astype(np.float32) * alpha + roi.astype(np.float32) * (1 - alpha)).astype(np.uint8)


def annotate(frame):
    with LOCK:
        objects = DET["objects"]
        stamp = DET["stamp"]
        size = DET["size"]
    if not objects or (time.time() - stamp) > DET_KEEP_SEC:
        return frame
    fh, fw = frame.shape[:2]
    if size != (fw, fh):
        return frame
    for i, obj in enumerate(objects):
        x1, y1, x2, y2 = obj["bbox"]
        color = COLORS[i % len(COLORS)]
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        label = "%s %d%%" % (obj.get("zh", obj.get("en", "?")), round(100 * obj["conf"]))
        chip = chip_for(label)
        if chip is not None:
            paste_chip(frame, chip, x1, max(0, y1 - chip.shape[0]))
    return frame


class Grabber(Node):
    def __init__(self, topic):
        super().__init__("camera_host_stream")
        self.bridge = CvBridge()
        self.create_subscription(RosImage, topic, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        if not is_active():
            return  # 没人在看，跳过编码和检测
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        with LOCK:
            LATEST["raw"] = frame
        out = annotate(frame) if want_detect() else frame
        ok, buf = cv2.imencode(".jpg", out, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        if ok:
            with LOCK:
                LATEST["jpg"] = buf.tobytes()
                LATEST["stamp"] = time.time()


_last_err = 0.0


def detect_loop():
    """异步跑 YOLO：拿最新原始帧，POST 给 8090，更新框。"""
    while True:
        if not want_detect():
            time.sleep(0.2)
            continue
        with LOCK:
            raw = LATEST["raw"]
        if raw is None:
            time.sleep(0.15)
            continue
        try:
            ok, buf = cv2.imencode(".jpg", raw, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if not ok:
                time.sleep(DETECT_PERIOD)
                continue
            req = urllib.request.Request(
                DETECT_URL, data=buf.tobytes(), headers={"Content-Type": "image/jpeg"})
            with urllib.request.urlopen(req, timeout=2.0) as resp:
                data = json.loads(resp.read().decode("utf-8", "replace"))
            if data.get("ok"):
                h, w = raw.shape[:2]
                with LOCK:
                    DET["objects"] = data.get("objects", [])
                    DET["stamp"] = time.time()
                    DET["size"] = (w, h)
        except Exception as exc:
            global _last_err
            now = time.time()
            if now - _last_err > 5.0:
                print("detect error: %s %s" % (type(exc).__name__, exc), flush=True)
                _last_err = now
        time.sleep(DETECT_PERIOD)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def do_GET(self):
        query = self.path.split("?", 1)[1] if "?" in self.path else ""
        detect_off = ("detect=0" in query) or ("detect=false" in query)
        detect_on = ("detect=1" in query) or ("detect=true" in query)

        if self.path.startswith("/health"):
            with LOCK:
                age = time.time() - LATEST["stamp"] if LATEST["stamp"] else -1
                ndet = len(DET["objects"])
            body = json.dumps({
                "ok": LATEST["jpg"] is not None,
                "age": round(age, 1),
                "streams": USE["streams"],
                "annotated_streams": USE["annotate"],
                "detections": ndet,
                "font": "cjk" if FONT is not None else "none",
            }).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if self.path.startswith("/snapshot"):
            asked = time.time()
            USE["snapshot"] = asked
            if detect_on:
                USE["snapshot_detect"] = asked
            deadline = asked + 2.0
            jpg = None
            while time.time() < deadline:
                with LOCK:
                    jpg = LATEST["jpg"]
                    stamp = LATEST["stamp"]
                if jpg and stamp >= asked - 0.05:
                    break
                time.sleep(0.02)
            USE["snapshot"] = time.time()
            if not jpg:
                self.send_error(503, "no frame")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(jpg)
            return

        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            USE["streams"] += 1
            if not detect_off:
                USE["annotate"] += 1
            try:
                while True:
                    with LOCK:
                        jpg = LATEST["jpg"]
                    if jpg:
                        self.wfile.write(b"--frame\r\n")
                        self.wfile.write(b"Content-Type: image/jpeg\r\n")
                        self.wfile.write(("Content-Length: %d\r\n\r\n" % len(jpg)).encode())
                        self.wfile.write(jpg)
                        self.wfile.write(b"\r\n")
                    time.sleep(0.066)
            except (BrokenPipeError, ConnectionResetError):
                return
            finally:
                USE["streams"] -= 1
                if not detect_off:
                    USE["annotate"] -= 1
            return

        self.send_error(404)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8081)
    ap.add_argument("--topic", default="/image_raw")
    args = ap.parse_args()

    rclpy.init()
    node = Grabber(args.topic)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    threading.Thread(target=detect_loop, daemon=True).start()

    def watchdog():
        """有人看画面时，8 秒收不到新帧就退出，交给外层 start_camera_stream.sh 重启。
        没人看的时候不判断，避免空闲时自己把自己杀掉。"""
        while True:
            time.sleep(2.0)
            with LOCK:
                stamp = LATEST["stamp"]
            if is_active() and stamp and (time.time() - stamp) > 8.0:
                print("camera stream stalled for >8s, exiting for restart", flush=True)
                os._exit(1)

    threading.Thread(target=watchdog, daemon=True).start()

    srv = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    print("camera host stream on 0.0.0.0:%d (topic %s, detect %s)"
          % (args.port, args.topic, DETECT_URL), flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
