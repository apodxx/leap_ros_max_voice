# UWB 标签固件 — 近处摇摆修正版（swayfix）

基于 `../uwb_tag_baseline50`（`DISTANCE3 = 0.50`、迟滞 70/110），在它之上改了三处，
都在 `compute_angle_send_to_anthor0()` 里：

| # | 改动 | 为什么 |
|---|---|---|
| 1 | 迟滞带 **70/110 → 80/100**（出 90 不变） | 原来角度要摆 ±20° 才动作，摆幅大；收窄后 ±10°，左右摆幅砍半 |
| 2 | **距离回差**：`dis1 <= 1.20` → S；`dis1 > 1.35` 才恢复 F/L/R | 原来在 1.2 边界，噪声一来就 S/F/S/F 反复 |
| 3 | `acos()` 输入钳到 [-1, 1] | 噪声 / 几何退化时 cos 可能 >1，acos 返回 NaN |

具体代码改动：

```c
static uint8 follow_stop = 0;    // 1 = 距离太近已停（带回差）
...
if(cos > 1.0f)  cos = 1.0f;   /* 噪声 / 几何退化时避免 acos(NaN) */
if(cos < -1.0f) cos = -1.0f;
...
if(dis1 <= 1.20) follow_stop = 1;
else if(dis1 > 1.35) follow_stop = 0;
if(!follow_stop) { ... F/L/R 状态机（阈值 80/100，出 90）... }
else            { ... S ... }
```

## 烧录

```powershell
& 'C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe' `
    -c SWD -P firmware\uwb_tag_swayfix\uwb_tag_swayfix.hex -V -Rst
```

### 已烧录记录

| 项 | 值 |
|---|---|
| 日期 | 2026-12-19 |
| 目标 | Device ID 0x410（STM32F10xx 中容量 64 KB），3.2 V |
| 结果 | Verification...OK，Programmed memory Checksum: **0x00182849** |

## 编译信息

- Keil ARMCC V5.05，target ds_twr_init，0 Error
- Code=14328 RO=2556 RW=832 ZI=1856（上一版 14288/2556/824/1856）
- 产物 `uwb_tag_swayfix.hex` 48,463 字节

## 还要调怎么办

| 现象 | 改哪里 |
|---|---|
| 还摆 | 迟滞带再收：80/100 → 85/95 |
| 转向太频繁 / 太急 | 放宽回 75/105 |
| 停得远 / 不能启动 | 距离回差 1.20 / 1.35 两个数（米）自己调 |
| 想回退 | 烧 `firmware\uwb_tag_baseline50\uwb_tag_baseline50.hex`（直行好、近处偶尔摆的那版）|

改的是 `main.c` 里的数字，改完 Keil 重新 Build 即可（工程用厂商 `TWR-50.rar` 里的
`Project\ds_twr_init\MDK-ARM\Project.uvprojx`，覆盖 main.c 即可）。
