<template>
  <div class="card uwb-card">
    <div class="card-header">
      <span>UWB 跟随</span>
      <span class="uwb-badge" :class="badgeClass">{{ badgeText }}</span>
    </div>

    <div class="card-body">
      <!-- 实时数据 -->
      <div class="uwb-metrics">
        <div class="uwb-tile">
          <span class="uwb-label">基站0</span>
          <strong class="uwb-value">{{ fmt(live?.d0) }}<em>m</em></strong>
        </div>
        <div class="uwb-tile">
          <span class="uwb-label">基站1</span>
          <strong class="uwb-value">{{ fmt(live?.d1) }}<em>m</em></strong>
        </div>
        <div class="uwb-tile">
          <span class="uwb-label">角度偏差</span>
          <strong class="uwb-value" :class="angleClass">{{ fmt(live?.theta, 1) }}<em>°</em></strong>
        </div>
      </div>

      <!-- 状态行 -->
      <div class="uwb-state-row">
        <span class="uwb-dot" :class="stateDotClass"></span>
        <strong>{{ live?.state || '未启动' }}</strong>
        <span class="uwb-state-tip">{{ stateTip }}</span>
      </div>

      <!-- 指令 -->
      <div class="uwb-cmd-row">
        <span>输出</span>
        <code>vx {{ fmt(live?.vx, 2) }}</code>
        <code>wz {{ fmt(live?.wz, 2) }}</code>
        <span v-if="!dataFresh" class="uwb-warn">无数据</span>
      </div>

      <!-- 主按钮 -->
      <button v-if="!running" class="btn btn-connect uwb-main-btn" :disabled="busy" @click="start">
        {{ busy ? '启动中…' : '启动跟随' }}
      </button>
      <button v-else class="btn btn-disconnect uwb-main-btn" :disabled="busy" @click="stop">
        {{ busy ? '停止中…' : '停止跟随' }}
      </button>

      <!-- 次按钮 -->
      <div class="uwb-sub-actions">
        <button class="uwb-btn-ghost" :disabled="!running || !dataFresh" @click="calibrate">校准</button>
        <button class="uwb-btn-ghost" :disabled="busy" @click="recoverDevice">恢复设备</button>
      </div>

      <!-- 参数 -->
      <details class="uwb-params">
        <summary>参数调整</summary>
        <label v-for="p in paramDefs" :key="p.key" class="uwb-param-row">
          <span>{{ p.label }}</span>
          <input v-model.number="params[p.key]" type="number" :step="p.step" :min="p.min">
        </label>
        <label class="uwb-param-row">
          <span>左右取反</span>
          <input v-model="params.invert_steer" type="checkbox">
        </label>
        <button class="uwb-btn-ghost uwb-save" :disabled="busy" @click="save">保存参数</button>
      </details>

      <div v-if="message" class="uwb-msg">{{ message }}</div>
    </div>
  </div>
</template>

<script setup>
import { computed, onMounted, onUnmounted, reactive, ref } from 'vue'

const API_BASE = `http://${window.location.hostname}:3000/api`

const running = ref(false)
const device = ref(false)
const live = ref(null)
const dataFresh = ref(false)
const busy = ref(false)
const message = ref('')

const params = reactive({
  baseline: 0.32,
  r0_offset: 0,
  invert_steer: true,
  stop_distance: 1.1,
  linear_speed: 0.2,
  align_rate: 0.55,
  search_rate: 0.5,
  k_steer: 0.008,
  max_turn: 0.6,
  align_tol_deg: 10,
  filter_len: 10
})

const paramDefs = [
  { key: 'baseline', label: '基站间距 m', step: 0.01, min: 0.1 },
  { key: 'stop_distance', label: '停车距离 m', step: 0.05, min: 0.5 },
  { key: 'linear_speed', label: '直行速度', step: 0.01, min: 0.1 },
  { key: 'align_rate', label: '对准角速度', step: 0.05, min: 0.1 },
  { key: 'search_rate', label: '扫描角速度', step: 0.05, min: 0.1 },
  { key: 'k_steer', label: '修正增益', step: 0.001, min: 0 },
  { key: 'max_turn', label: '最大角速度', step: 0.05, min: 0.1 },
  { key: 'align_tol_deg', label: '对准容差 °', step: 1, min: 2 },
  { key: 'filter_len', label: '滤波帧数', step: 1, min: 1 }
]

const badgeText = computed(() => {
  if (!device.value) return '设备未连接'
  if (!running.value) return '未启动'
  return dataFresh.value ? '运行中' : '无数据'
})

const badgeClass = computed(() => {
  if (!device.value) return 'bad'
  if (!running.value) return 'idle'
  return dataFresh.value ? 'ok' : 'warn'
})

const stateTip = computed(() => {
  const map = {
    STOP: '距离够近，等待',
    ALIGN: '原地转向对准',
    APPROACH: '直行跟随',
    SEARCH: '目标可能在后方，扫描中'
  }
  return map[live.value?.state] || ''
})

const stateDotClass = computed(() => {
  const st = live.value?.state
  if (st === 'APPROACH') return 'run'
  if (st === 'ALIGN' || st === 'SEARCH') return 'turn'
  return 'idle'
})

const angleClass = computed(() => {
  const t = live.value?.theta
  const tol = params.align_tol_deg || 10
  if (typeof t !== 'number') return ''
  return Math.abs(t) <= tol ? 'ok' : 'warn'
})

function fmt(v, digits = 2) {
  return typeof v === 'number' && Number.isFinite(v) ? v.toFixed(digits) : '--'
}

let editing = false

async function fetchStatus() {
  try {
    const res = await fetch(`${API_BASE}/uwb/status`, { cache: 'no-store' })
    if (!res.ok) throw new Error(`HTTP ${res.status}`)
    const data = await res.json()
    running.value = !!data.running
    device.value = !!data.device
    live.value = data.live || null
    dataFresh.value = !!data.dataFresh
    if (data.params && !editing) {
      for (const key of Object.keys(params)) {
        if (data.params[key] !== undefined) params[key] = data.params[key]
      }
    }
  } catch {
    running.value = false
  }
}

async function start() {
  busy.value = true
  message.value = ''
  try {
    const res = await fetch(`${API_BASE}/uwb/start`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(params)
    })
    const data = await res.json()
    message.value = data.message || data.error || ''
    await fetchStatus()
  } catch (err) {
    message.value = `启动失败: ${err.message}`
  } finally {
    busy.value = false
  }
}

async function stop() {
  busy.value = true
  try {
    const res = await fetch(`${API_BASE}/uwb/stop`, { method: 'POST' })
    const data = await res.json()
    message.value = data.message || ''
    await fetchStatus()
  } catch (err) {
    message.value = `停止失败: ${err.message}`
  } finally {
    busy.value = false
  }
}

async function save() {
  busy.value = true
  editing = true
  try {
    const res = await fetch(`${API_BASE}/uwb/config`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(params)
    })
    const data = await res.json()
    message.value = data.success ? '参数已保存，重启跟随生效' : (data.error || '保存失败')
  } catch (err) {
    message.value = `保存失败: ${err.message}`
  } finally {
    busy.value = false
    editing = false
  }
}

async function calibrate() {
  // 距离差补偿：把当前角度归零
  const t = live.value?.theta
  if (typeof t !== 'number') return
  params.r0_offset = Number((params.r0_offset + Math.sin((t * Math.PI) / 180) * params.baseline * (params.invert_steer ? 1 : -1)).toFixed(3))
  await save()
  message.value = `已校准，补偿 r0_offset = ${params.r0_offset} m`
}

async function recoverDevice() {
  busy.value = true
  message.value = '正在给 USB 端口断电…约 10 秒'
  try {
    const res = await fetch(`${API_BASE}/uwb/recover`, { method: 'POST' })
    const data = await res.json()
    for (let i = 0; i < 12; i += 1) {
      await new Promise((r) => setTimeout(r, 1000))
      await fetchStatus()
      if (dataFresh.value) break
    }
    message.value = dataFresh.value ? '设备已恢复' : (data.message || '仍无数据，检查标签是否开机')
  } catch (err) {
    message.value = `恢复失败: ${err.message}`
  } finally {
    busy.value = false
  }
}

let timer = null
onMounted(() => {
  fetchStatus()
  timer = setInterval(fetchStatus, 1000)
})
onUnmounted(() => {
  if (timer) clearInterval(timer)
})
</script>

<style scoped>
.uwb-card .card-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
}

.uwb-badge {
  font-size: 12px;
  padding: 2px 10px;
  border-radius: 999px;
  border: 1px solid #cbd5e1;
  color: #475569;
  background: #f8fafc;
  white-space: nowrap;
}
.uwb-badge.ok { border-color: #22c55e; color: #15803d; background: #f0fdf4; }
.uwb-badge.warn { border-color: #f59e0b; color: #b45309; background: #fffbeb; }
.uwb-badge.bad { border-color: #ef4444; color: #b91c1c; background: #fef2f2; }

.uwb-metrics {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 8px;
}

.uwb-tile {
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  border-radius: 10px;
  padding: 8px 10px;
  min-width: 0;
}
.uwb-label {
  display: block;
  font-size: 11px;
  color: #64748b;
  margin-bottom: 2px;
  white-space: nowrap;
}
.uwb-value {
  display: block;
  font-size: 17px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
  line-height: 1.15;
}
.uwb-value em {
  font-style: normal;
  font-size: 11px;
  color: #94a3b8;
  margin-left: 2px;
}
.uwb-value.ok { color: #15803d; }
.uwb-value.warn { color: #b45309; }

.uwb-state-row {
  display: flex;
  align-items: center;
  gap: 6px;
  margin: 10px 0 6px;
  font-size: 13px;
  color: #334155;
}
.uwb-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  background: #94a3b8;
  flex: 0 0 auto;
}
.uwb-dot.run { background: #22c55e; box-shadow: 0 0 0 3px rgba(34, 197, 94, 0.18); }
.uwb-dot.turn { background: #f59e0b; box-shadow: 0 0 0 3px rgba(245, 158, 11, 0.18); }
.uwb-state-tip {
  color: #94a3b8;
  font-size: 12px;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.uwb-cmd-row {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  color: #64748b;
  padding-bottom: 10px;
  border-bottom: 1px solid #eef2f7;
}
.uwb-cmd-row code {
  background: #f1f5f9;
  border-radius: 5px;
  padding: 2px 7px;
  color: #334155;
  font-variant-numeric: tabular-nums;
}
.uwb-warn { color: #dc2626; margin-left: auto; }

.uwb-main-btn {
  width: 100%;
  margin-top: 10px;
}

.uwb-sub-actions {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
  margin-top: 8px;
}
.uwb-btn-ghost {
  appearance: none;
  border: 1px solid #cbd5e1;
  background: #fff;
  color: #334155;
  border-radius: 8px;
  padding: 8px 10px;
  font-size: 13px;
  cursor: pointer;
}
.uwb-btn-ghost:hover:not(:disabled) { background: #f8fafc; }
.uwb-btn-ghost:disabled { opacity: 0.5; cursor: not-allowed; }

.uwb-params {
  margin-top: 12px;
  border-top: 1px solid #eef2f7;
  padding-top: 10px;
}
.uwb-params summary {
  cursor: pointer;
  font-size: 13px;
  color: #475569;
  user-select: none;
}
.uwb-param-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  margin: 8px 0;
  font-size: 13px;
  color: #334155;
}
.uwb-param-row input[type='number'] {
  width: 92px;
  padding: 5px 8px;
  border: 1px solid #cbd5e1;
  border-radius: 7px;
  font-size: 13px;
  text-align: right;
}
.uwb-save { width: 100%; margin-top: 8px; }

.uwb-msg {
  margin-top: 10px;
  font-size: 12px;
  color: #0f766e;
  background: #f0fdfa;
  border: 1px solid #99f6e4;
  border-radius: 8px;
  padding: 7px 10px;
}
</style>
