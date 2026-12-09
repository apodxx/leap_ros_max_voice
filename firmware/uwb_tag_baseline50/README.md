# UWB 跟随标签固件（基线 50 cm 版）

蓝点 BP-TWR-50（BPHero UWB Location V3.1 / 16MHz / V4.1 源码）**标签（tag / ds_twr_init）**固件，
按基站 0↔1 = **50 cm** 重新编译。锚点固件（ds_twr_resp）不用改。

## 改了什么

在厂商原始 `main.c` 基础上：

| 项 | 厂商原版 | 本仓库 |
|---|---|---|
| `#define DISTANCE3`（基站间距 m） | 0.27 | **0.50** |
| 跟随模式 `#if 0` → `#if 1` | 关闭 | 打开 |
| 触发距离 | `dis1 > 1` | `dis1 > 1.2` |
| 转向判据 | `angle>110 右 / angle<75 左` | **施密特迟滞**：进 70/110，出 90/90 |
| 状态复位 | 无 | `S` 时 `follow_state = 0` |

角度公式（在 tag 上算，结果以 F/L/R/S 字符发给基站0）：

```
dis1 = anchor0→tag, dis2 = anchor1→tag, b = DISTANCE3
cos(θ) = (dis1² + b² - dis2²) / (2·dis1·b)
```

`b` 必须等于**实际**间距，否则 cos 可能 >1 → `acos` 返回 NaN →
所有比较都为假 → **车只会直行，永远不会转弯**。

## 重新编译

1. 解压厂商源码包 `TWR-50.rar`（密码随购买凭证，源码说明里写明需联系客服）。
2. 用本目录 `main.c` 覆盖 `Project/ds_twr_init/main.c`。
3. Keil 打开 `Project/ds_twr_init/MDK-ARM/Project.uvprojx`，`Rebuild`。
   - 工具链：ARMCC V5.05（`D:\Keil_v5\ARM\ARMCC\Bin`）
   - 命令行方式：`UV4.exe -b Project.uvprojx -j0 -o build.log`
4. 产物：`Project/ds_twr_init/MDK-ARM/STM3210E-EVAL/STM3210E-EVAL.hex`

## 烧录（ST-Link）

```powershell
& 'C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe' `
    -c SWD -P .\uwb_tag_baseline50.hex -V -Rst
```

`-c SWD` 连接、`-P` 烧写并校验、`-V` 校验、`-Rst` 复位运行。
烧完标签 OLED 应显示 `angle: xx.xx m`，基站0 串口按 F/L/R/S 输出。

### 已烧录记录

| 项 | 值 |
|---|---|
| 日期 | 2026-12-09 |
| 目标芯片 | Device ID **0x410**（STM32F10x 中容量，**64 KB Flash**），目标电压 3.2 V |
| 固件大小 | 17,172 字节（0x08000000 ~ 0x08004314，16.8 KB）|
| 结果 | `Verification...OK`，`Programmed memory Checksum: 0x00181C0B` |

> 注意：Keil 工程 target 名叫 `STM3210E-EVAL`（F103ZE/512KB 模板），
> 但代码只有 16.8 KB、起始 0x08000000，所以在 64 KB 的中容量片子上跑没问题。
> 若以后代码涨到 64 KB 以上，记得把工程 target 改成对应容量。


## 验证要点

- 标签放在基站 0↔1 中垂线上 **1.5~2 m**：应输出 `F`，OLED 角度 ≈ 90°。
- 往左挪 30~40 cm：应 `L`；往右：`R`；退到 1 m 内：`S`。
- 如果角度系统性地偏向一侧，说明基站0 的测距偏置（天线延时）没标定，
  需要量一段已知距离再修正（见 `docs/调试踩坑记录.md`）。
