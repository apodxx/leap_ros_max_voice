// UWB 跟随服务：启动/停止节点、读取状态、保存参数
import { spawn } from 'node:child_process';
import fs from 'node:fs';

const STATUS_FILE = '/tmp/uwb_status.json';
const CONFIG_FILE = '/home/nvidia/ros2_web/uwb_config.json';
const NODE_SCRIPT = '/home/nvidia/ros2_web/uwb_follow_node.py';
const LOG_FILE = '/home/nvidia/logs/uwb_follow.log';

const DEFAULTS = {
  port: '/dev/uwb_uart',
  linear_speed: 0.45,
  turn_rate: 0.8,
  arc_linear: 0.3,
  stop_speed: 0.0,
  timeout: 0.6,
  publish_rate: 20.0,
  enabled: true,
  smooth: 1.0,
};

const INT_PARAMS = new Set([]);
const BOOL_PARAMS = new Set(['invert_steer', 'enabled']);

function paramArg(key, value) {
  if (BOOL_PARAMS.has(key)) return value ? 'true' : 'false';
  const num = Number(value);
  if (!Number.isFinite(num)) return String(value);
  if (INT_PARAMS.has(key)) return String(Math.round(num));
  return num.toFixed(3);
}

function readConfig() {
  try {
    return { ...DEFAULTS, ...JSON.parse(fs.readFileSync(CONFIG_FILE, 'utf8')) };
  } catch {
    return { ...DEFAULTS };
  }
}

function writeConfig(cfg) {
  try {
    fs.writeFileSync(CONFIG_FILE, JSON.stringify(cfg, null, 2));
  } catch (err) {
    console.error('写 UWB 配置失败:', err.message);
  }
}

export function installUwb(app) {
  let proc = null;

  function isRunning() {
    return !!(proc && proc.exitCode === null);
  }

  function statusPayload() {
    let live = null;
    try {
      live = JSON.parse(fs.readFileSync(STATUS_FILE, 'utf8'));
    } catch {
      live = null;
    }
    const ageSec = live ? Date.now() / 1000 - live.ts : null;
    return {
      running: isRunning(),
      device: fs.existsSync(readConfig().port || '/dev/uwb'),
      params: readConfig(),
      live,
      statusAge: ageSec,
      dataFresh: !!live && ageSec !== null && ageSec < 2,
    };
  }

  app.get('/api/uwb/status', (req, res) => {
    res.json(statusPayload());
  });

  app.post('/api/uwb/config', (req, res) => {
    const merged = { ...readConfig() };
    if (req.body && req.body.steer_offset !== undefined && req.body.r0_offset === undefined) {
      req.body.r0_offset = -Number(req.body.steer_offset);
    }
    for (const key of Object.keys(DEFAULTS)) {
      if (req.body && req.body[key] !== undefined) {
        merged[key] = typeof DEFAULTS[key] === 'boolean'
          ? (req.body[key] === true || req.body[key] === 'true')
          : (typeof DEFAULTS[key] === 'string' ? String(req.body[key]) : Number(req.body[key]));
      }
    }
    writeConfig(merged);
    res.json({ success: true, params: merged });
  });

  app.post('/api/uwb/start', (req, res) => {
    if (isRunning()) {
      return res.json({ success: true, message: 'UWB 跟随已在运行' });
    }
    if (req.body && typeof req.body === 'object') {
      const merged = { ...readConfig() };
      for (const key of Object.keys(DEFAULTS)) {
        if (req.body[key] !== undefined) {
          merged[key] = typeof DEFAULTS[key] === 'boolean'
            ? (req.body[key] === true || req.body[key] === 'true')
            : (typeof DEFAULTS[key] === 'string' ? String(req.body[key]) : Number(req.body[key]));
        }
      }
      writeConfig(merged);
    }
    const cfg = readConfig();
    const args = [];
    for (const key of Object.keys(DEFAULTS)) {
      args.push('-p', `${key}:=${paramArg(key, cfg[key])}`);
    }
    const cmd = [
      'source /opt/ros/humble/setup.bash',
      'source /home/nvidia/chuyun_ws/install/local_setup.bash',
      'export ROS_DOMAIN_ID=0',
      `exec python3 -u ${NODE_SCRIPT} --ros-args ${args.join(' ')}`,
    ].join(' && ');

    try {
      fs.mkdirSync('/home/nvidia/logs', { recursive: true });
      const log = fs.openSync(LOG_FILE, 'a');
      proc = spawn('bash', ['-lc', cmd], {
        detached: true,
        stdio: ['ignore', log, log],
      });
      proc.on('exit', () => {
        proc = null;
      });
      proc.unref();
      res.json({ success: true, message: 'UWB 跟随已启动', params: cfg });
    } catch (err) {
      res.status(500).json({ success: false, error: err.message });
    }
  });

  // 校准：把当前 (d1-d0) 记为基站0 的系统偏差，使正前方时角度为 0
  app.post('/api/uwb/calibrate', (req, res) => {
    let live = null;
    try {
      live = JSON.parse(fs.readFileSync(STATUS_FILE, 'utf8'));
    } catch {
      return res.status(400).json({ success: false, error: '没有实时数据，先启动跟随并等数据' });
    }
    const d0 = Number(live.d0 || 0);
    const d1 = Number(live.d1 || 0);
    if (!d0 || !d1) {
      return res.status(400).json({ success: false, error: '距离无效' });
    }
    const cfg = readConfig();
    cfg.r0_offset = Number((d0 - d1).toFixed(3));   // 使 (d1 - (d0 - offset)) = 0
    writeConfig(cfg);
    res.json({ success: true, r0_offset: cfg.r0_offset, d0, d1 });
  });

  // USB 断电复位：给集线器 1-2 的端口 3 断电 2 秒（UWB 挂在这个子树上）
  app.post('/api/uwb/recover', (req, res) => {
    try {
      const child = spawn('bash', ['-lc',
        'sudo -n /usr/sbin/uhubctl -l 1-2 -p 3 -a cycle -d 2 2>&1 || true',
      ]);
      let out = '';
      child.stdout.on('data', (d) => { out += d.toString(); });
      child.on('exit', () => {
        res.json({ success: true, message: '已给 UWB 端口断电重启，等 8 秒后设备会重新枚举', output: out.slice(-400) });
      });
    } catch (err) {
      res.status(500).json({ success: false, error: err.message });
    }
  });

  app.post('/api/uwb/stop', (req, res) => {
    try {
      spawn('bash', ['-lc', "pkill -f '[u]wb_follow_node.py' || true; pkill -f '[u]wb_follow_uwb.py' || true; pkill -f '[u]wb_follow_v2.py' || true"], { stdio: 'ignore' });
    } catch (err) {
      console.error('停止 UWB 失败:', err.message);
    }
    proc = null;
    // 立刻发一帧零速，避免整形节点保持旧值
    spawn('bash', ['-lc',
      'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=0 && ' +
      'timeout 3 ros2 topic pub --once /cmd_vel_raw geometry_msgs/msg/Twist ' +
      '"{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" || true',
    ], { stdio: 'ignore' });
    res.json({ success: true, message: 'UWB 跟随已停止' });
  });
}
