#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""本地 YOLO 检测服务，给网页「摄像头 → 识别」按钮用。

    GET  /health        模型/设备状态
    POST /detect        body = 原始 JPEG，返回 {"ok":true,"objects":[{zh,en,conf,pos,bbox}]}

启动：
    python3 yolo_detect_server.py            # 默认 127.0.0.1:8090
"""
import io
import time

import torch
import uvicorn
from fastapi import FastAPI, Request
from fastapi.responses import JSONResponse
from PIL import Image
from ultralytics import YOLO

MODEL_PATH = "/home/nvidia/models/yolo11n.pt"
CONF = 0.30
IMGSZ = 640

# COCO 80 类中文名（按 ultralytics 的 id 顺序）
ZH = [
    "人", "自行车", "汽车", "摩托车", "飞机", "公交车", "火车", "卡车", "船", "红绿灯",
    "消防栓", "停车标志", "停车计时器", "长椅", "鸟", "猫", "狗", "马", "羊", "牛",
    "大象", "熊", "斑马", "长颈鹿", "背包", "雨伞", "手提包", "领带", "行李箱", "飞盘",
    "滑雪板", "单板滑雪", "球", "风筝", "棒球棒", "棒球手套", "滑板", "冲浪板", "网球拍", "瓶子",
    "酒杯", "杯子", "叉子", "刀", "勺子", "碗", "香蕉", "苹果", "三明治", "橙子",
    "西兰花", "胡萝卜", "热狗", "披萨", "甜甜圈", "蛋糕", "椅子", "沙发", "盆栽", "床",
    "餐桌", "马桶", "电视", "笔记本电脑", "鼠标", "遥控器", "键盘", "手机", "微波炉", "烤箱",
    "烤面包机", "水槽", "冰箱", "书", "时钟", "花瓶", "剪刀", "泰迪熊", "吹风机", "牙刷",
]

app = FastAPI(title="chuyun-yolo")
model = None
device = "cpu"


def zh_of(name):
    try:
        idx = list(model.names.values()).index(name)
        return ZH[idx] if idx < len(ZH) else name
    except Exception:
        return name


def pos_of(box, w, h):
    x1, y1, x2, y2 = box
    cx = (x1 + x2) / 2.0 / max(w, 1)
    area = max(0.0, (x2 - x1)) * max(0.0, (y2 - y1)) / max(w * h, 1)
    side = "左侧" if cx < 0.34 else ("右侧" if cx > 0.66 else "中间")
    dist = "近处" if area > 0.18 else ("中距" if area > 0.05 else "远处")
    return side + "·" + dist


@app.on_event("startup")
def load_model():
    global model, device
    device = "cuda:0" if torch.cuda.is_available() else "cpu"
    model = YOLO(MODEL_PATH)
    model.to(device)
    model.predict(Image.new("RGB", (640, 480), 0), verbose=False)  # 预热
    print(f"[yolo] loaded {MODEL_PATH} on {device}", flush=True)


@app.get("/health")
def health():
    return {"ok": model is not None, "device": device, "model": MODEL_PATH, "conf": CONF}


@app.post("/detect")
async def detect(request: Request):
    raw = await request.body()
    if not raw:
        return JSONResponse({"ok": False, "error": "empty body"}, status_code=400)
    t0 = time.time()
    try:
        img = Image.open(io.BytesIO(raw)).convert("RGB")
    except Exception as e:
        return JSONResponse({"ok": False, "error": f"bad image: {e}"}, status_code=400)

    w, h = img.size
    results = model.predict(img, conf=CONF, imgsz=IMGSZ, verbose=False)
    boxes = results[0].boxes
    objects = []
    for box, cls, conf in zip(boxes.xyxy.tolist(), boxes.cls.tolist(), boxes.conf.tolist()):
        en = model.names[int(cls)]
        objects.append({
            "zh": zh_of(en),
            "en": en,
            "conf": round(float(conf), 3),
            "pos": pos_of(box, w, h),
            "bbox": [int(v) for v in box],
        })
    objects.sort(key=lambda o: o["conf"], reverse=True)
    return {
        "ok": True,
        "objects": objects[:10],
        "count": len(objects),
        "width": w,
        "height": h,
        "elapsed_ms": int((time.time() - t0) * 1000),
    }


if __name__ == "__main__":
    uvicorn.run(app, host="127.0.0.1", port=8090, log_level="warning")
