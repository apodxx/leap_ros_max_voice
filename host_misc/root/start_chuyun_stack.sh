#!/bin/bash
# Start the chuyun ROS 2 stack + web console on NVIDIA Orin NX (Ubuntu 22.04 / ROS 2 Humble).
# Idempotent: already-running parts are left untouched.

source /opt/ros/humble/setup.bash
source /home/nvidia/chuyun_ws/install/local_setup.bash
source /home/nvidia/ros2_ws/install/local_setup.bash 2>/dev/null
source /home/nvidia/micro_ros_ws/install/local_setup.bash
export ROS_DOMAIN_ID=0

HOME_DIR=/home/nvidia
LOG_DIR=$HOME_DIR/logs
mkdir -p "$LOG_DIR"
BOARD_IP=${BOARD_IP:-192.168.31.117}

# 1) micro-ROS agent (UDP 8888)
if ! pgrep -f '[m]icro_ros_agent.*udp4' >/dev/null 2>&1; then
  echo "starting micro-ROS agent"
  setsid nohup ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4 \
    > "$LOG_DIR/agent.log" 2>&1 < /dev/null &
else
  echo "micro-ROS agent already running"
fi
sleep 3

# 1.5) 主控只在 micro-ROS 任务重启时才会重连 agent，没连上就踢一下
sleep 4
if ! grep -q 'session established' "$LOG_DIR/agent.log" 2>/dev/null; then
  AGENT_IP=$(hostname -I | awk '{print $1}')
  echo "no micro-ROS session yet, kicking board (agent $AGENT_IP)"
  curl -s -m 5 -X POST -H 'Content-Type: application/x-www-form-urlencoded' \
    --data "comm_mode=micro_ros&chassis_type=mecanum&microros_agent_ip=$AGENT_IP&microros_agent_port=8888" \
    "http://$BOARD_IP/api/runtime-config" >/dev/null 2>&1
  sleep 4
fi

# 1.8) cmd_vel 整形（限幅 + 符号翻转 + 最小速度补偿 + 原地转改弧线）
if ! pgrep -f '[c]md_vel_shaper.py' >/dev/null 2>&1; then
  echo "starting cmd_vel_shaper"
  setsid nohup python3 "$HOME_DIR/ros2_web/cmd_vel_shaper.py" > "$LOG_DIR/cmd_vel_shaper.log" 2>&1 < /dev/null &
else
  echo "cmd_vel_shaper already running"
fi

# 1.9) 地图中继（导航模式 /map 只发一次 latched，网页 volatile 收不到）
if ! pgrep -f '[m]ap_relay.py' >/dev/null 2>&1; then
  echo "starting map_relay"
  setsid nohup python3 "$HOME_DIR/ros2_web/map_relay.py" > "$LOG_DIR/map_relay.log" 2>&1 < /dev/null &
fi

# 1.95) 扫描归一化：karto 要求点数恒定、且不能有 NaN
if ! pgrep -f '[s]can_normalizer.py' >/dev/null 2>&1; then
  echo "starting scan_normalizer"
  setsid nohup python3 "$HOME_DIR/ros2_web/scan_normalizer.py" \
    > "$LOG_DIR/scan_normalizer.log" 2>&1 < /dev/null &
else
  echo "scan_normalizer already running"
fi

# 2) chassis bringup: robot_state_publisher, EKF, 适配器
if ! pgrep -f '[c]huyun_bringup.launch.py' >/dev/null 2>&1; then
  echo "starting chuyun_bringup"
  setsid nohup ros2 launch chuyun_bringup chuyun_bringup.launch.py \
    > "$LOG_DIR/chuyun_bringup.log" 2>&1 < /dev/null &
else
  echo "chuyun_bringup already running"
fi

# 3) web telemetry helpers
for node in web_odom_throttle web_tf_aggregator; do
  if ! pgrep -f "[r]os2 run chuyun_bringup $node" >/dev/null 2>&1; then
    echo "starting $node"
    setsid nohup ros2 run chuyun_bringup "$node" \
      > "$LOG_DIR/${node}.log" 2>&1 < /dev/null &
  else
    echo "$node already running"
  fi
done
sleep 3

# 4) web console: backend 3000 + foxglove 8765 + frontend 5173
if ! pgrep -f '[s]erver.js' >/dev/null 2>&1; then
  echo "starting web console"
  cd "$HOME_DIR/ros2_web" || exit 1
  setsid nohup bash start_console.sh > "$LOG_DIR/ros2_web_console.log" 2>&1 < /dev/null &
else
  echo "web console already running"
fi

# 5) 语音模块 -> /cmd_vel_raw（必须走整形节点）
if [ -e /dev/voice ]; then
  if ! pgrep -f '[v]oice_cmd_node.py' >/dev/null 2>&1; then
    echo "starting voice_cmd_node"
    cd "$HOME_DIR/ai_voice_module" || exit 1
    setsid nohup python3 voice_cmd_node.py --ros-args \
      -r /cmd_vel:=/cmd_vel_raw \
      -p port:=/dev/voice -p linear_speed:=0.50 -p angular_speed:=0.80 -p hold:=1.5 \
      > "$LOG_DIR/voice_cmd.log" 2>&1 < /dev/null &
  else
    echo "voice_cmd_node already running"
  fi
else
  echo "voice module /dev/voice not present; skip voice control"
fi

# 6) LDROBOT STL-27L 激光雷达 (/dev/lidar -> /scan)
if [ -e /dev/lidar ]; then
  if ! pgrep -f '[l]dlidar_stl_ros2_node' >/dev/null 2>&1; then
    echo "starting ldlidar"
    setsid nohup ros2 launch ldlidar_stl_ros2 stl27l.launch.py \
      > "$LOG_DIR/lidar_launch.log" 2>&1 < /dev/null &
    sleep 3
  else
    echo "ldlidar already running"
  fi
else
  echo "lidar /dev/lidar not present; skip"
fi

# 7) Astra Pro 彩色相机 (/dev/video0 -> /image_raw -> MJPEG :8081)
#    v4l2_camera 不支持 MJPG（会 abort），YUYV 640x480@30 最稳
#    具体启停交给 start_camera_stream.sh（内含节点 + 数据流的看门狗）
if [ -e /dev/video0 ]; then
  if ! pgrep -f '[s]tart_camera_stream.sh' >/dev/null 2>&1; then
    echo "starting astra color camera + MJPEG stream"
    setsid nohup bash "$HOME_DIR/ros2_web/start_camera_stream.sh" \
      > "$LOG_DIR/camera_stream.log" 2>&1 < /dev/null &
    sleep 3
  else
    echo "camera stream already running"
  fi
else
  echo "camera /dev/video0 not present; skip camera"
fi

# 8) 本地 YOLO 检测服务 (127.0.0.1:8090)，给网页「识别」按钮用
if [ -f "$HOME_DIR/models/yolo11n.pt" ]; then
  if ! pgrep -f '[y]olo_detect_server.py' >/dev/null 2>&1; then
    echo "starting yolo detect server"
    setsid nohup python3 "$HOME_DIR/ros2_web/yolo_detect_server.py" \
      > "$LOG_DIR/yolo_detect.log" 2>&1 < /dev/null &
    sleep 4
  else
    echo "yolo detect server already running"
  fi
else
  echo "yolo model missing; skip detect server"
fi

echo "start command issued"
