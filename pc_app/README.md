# PC 侧仪表盘（只读可视化 + 默认关闭的台架遥控）

```cmd
pc_app\run_dashboard.cmd            :: COM10 遥测 + COM8 调试台，115200
pc_app\run_dashboard.cmd COM7       :: 指定遥测端口
pc_app\run_dashboard.cmd --sim      :: 不接车，仿真一个移动机器人
```

## 它显示什么

| 区域 | 内容 |
|---|---|
| 地图 | **PC 侧本地重建的 OGM**：50 mm 栅格、`l_occ=+0.85`、`l_free=−0.40`、钳位 ±4.0、`p≥0.65` 判占据；未知深色、空闲青色、占据白色 |
| 点云 | 当前 360 束（红点），按位姿投影到地图 |
| 机器人 | 红色三角 + 圆心，方向 = 位姿航向 |
| 轨迹 | 青色折线（最近 600 个位姿） |
| **规划路径** | **蓝色折线**，来自车上 `PLAN:` 行（最后一段的 7–8 个点），末端标 `P`。**不是 PC 算的** |
| 格网 | 5×5 / 700 mm 的格边，标出列 1–5、行 5–1；起点紫圈、终点绿十字（默认 (2800,2800)） |
| 右侧 | 位姿/航向、速度/IMU、扫描龄期、链路、地图占据/空闲、**MCU 时序（T10/T50/STK/SAFE）**、最近事件 |
| 左下 | **速度曲线**（最近 300 帧，0–250 mm/s） |

快捷键：`空格` 暂停、`C` 清图、`S` 存 PNG。窗口里也能按按钮。

## 台架遥控（默认关闭）

勾选 **Enable bench commands** 后才会向车发命令，标题下出现红色
`BENCH CONTROL ON - PC sends Z / M / S (NOT for the scored run)`：

| 按钮 | 发送 | 说明 |
|---|---|---|
| Set start (Z) | `Z` ×2 | 把当前物理位置设成位姿原点；起点格只是标签/返程目标 |
| Send goal (M) | `M <col> <row>` | 让车从当前位姿规划到终点格（`M` 会保留地图） |
| Start (Z+M) | `Z Z M <col> <row>` | 和 `tools\maze_run.cmd` 同序：清位姿 + 开始 |
| Stop (S) | `S` | 停车、清路径 |
| Return | `M <start col> <start row>` | 规划回起点格 |

**正式评分/录像的自主跑不要勾选**：brief 要求 Sense→Think→Act 全在板上，
PC 不参与控制环。这里的按钮只是把人工会敲的命令做成按钮，等同 `bt_send`。

## 数据来源

- **COM10**：二进制遥测（20 Hz），`h/gz/ax/ay/n` + 360×u16 + `x,y`；位姿航向 = IMU 航向 + 90°。
- **COM8**（`--debug-port`，默认 COM8）：1 Hz 文本块，解析
  `PLAN:`（路径）、`T10:`/`T50:`（控制/慢任务）、`STK:`（8 个栈余量）、`SAFE:`、`[maze]`/`[guard]` 事件。
  若 COM8 被 `flash_and_monitor` 或抓包脚本占用，本程序会显示 `debug port off`，地图/点云仍正常。
- 地图是 PC 用位姿 + 扫描重建的，不是把车上 OGM 拷下来；参数相同、形状接近，
  但**不要拿它当车载地图的证据**。

## 无车演示

`--sim` 生成一个在 5×5/700 mm 场地里移动的机器人，帧格式与固件完全一致，
解析、建图、渲染、规划路径（无 PLAN 时为空）都跑同一份代码。截图：

```cmd
py -3 pc_app\dashboard.py --sim --snapshot pc_app\sim_snapshot.png --frames 40
```

## 依赖

`pyserial`、`numpy`、`Pillow`、`tkinter`（Python 自带）。见 `requirements.txt`。
