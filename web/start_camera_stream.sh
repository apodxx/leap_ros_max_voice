#!/bin/bash
# 摄像头看门狗：保证 v4l2_camera 节点活着 + MJPEG 服务活着。
# camera_host_stream.py 在 8 秒收不到新帧时会自退，这里负责把它拉起来。
# 由 start_chuyun_stack.sh 以 setsid nohup 方式启动，环境变量（ROS）已继承。
cd /home/nvidia/ros2_web || exit 1

start_camera_node() {
  if ! pgrep -f '[v]4l2_camera_node' >/dev/null 2>&1; then
    echo "[camera] starting v4l2_camera on /dev/video0"
    setsid nohup ros2 run v4l2_camera v4l2_camera_node --ros-args \
      -p video_device:=/dev/video0 \
      -p image_size:="[640, 480]" \
      -p pixel_format:=YUYV \
      -p output_encoding:=rgb8 \
      -r __node:=astra_color >> /home/nvidia/logs/camera_v4l2.log 2>&1 &
    sleep 4
  fi
}

while true; do
  start_camera_node
  echo "[camera] starting MJPEG server on :8081"
  python3 camera_host_stream.py --port 8081 --topic /image_raw
  echo "[camera] stream exited (code $?), restart in 2s"
  sleep 2
done
