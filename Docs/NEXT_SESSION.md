# 交接文档 —— A 阶段已完成，下一步集中一天上板（2026-12-06）

> **用途**：把当前状态交给一个零上下文的对话。把 §0 整段粘过去即可开始。
> 上一版（12-06 上午）已被本文件取代；历史细节在 git 历史和 `Docs/` 其它文档里。
>
> **本轮的结果**：A 阶段（不上板的活）**全部做完并提交**；车上固件**仍是 11-28 那版**，
> 新镜像**没有烧录过**。下一步是 §2.10 B 的"集中一天上板"。

---

## 0. 给新对话的开场白（整段复制）

```
继续 EBU6470U 团队项目：全嵌入式 2D-LiDAR AMR（NUCLEO-F446RE）。
最终目标写在 README.md 顶部；逐条完成度在 README.md §2 和 Docs/BRIEF_COMPLIANCE.md；
本文件是交接。

工程：D:\嵌入式小车\CodingDay_F446RE，分支 part2（= main）。
先读三份再动手：
  README.md                —— 项目总览 + 逐条完成度 + 1 Hz 字段 + 已知限制
  Docs/NEXT_SESSION.md     —— 本文件（当前状态 + 缺口 + 两阶段计划 + 坑）
  Docs/BRIEF_COMPLIANCE.md —— 对照 brief 的审计（停在 11-29；12-06 的缺口以 README §2 为准）

当前状态（2026-12-06 晚，**已上板**）：
- HEAD = A 阶段 6 个提交（ogm / astar / icp / filter+ogm / safety / A* 开关）+ 文档。
  构建 0 warning，镜像 text 143756 / data 128 / bss 87912。
- **板子上跑的就是这一版**（12-06 第三版：前两版上板抓了两个 bug，见 §1.1）。
  静止基线：`blk 24–25/s`、`q0/8`、`T10 10.00/41/13`、`SAFE: none`、`MAP: --`。
- 主机测试 12 组共 60 419 项全过：69/196/18/153/48/95/113/64/42/44/55895/3682。
- 单程 Start→Exit 已实车 2/2（11-28，旧固件），约 70 s（手机秒表）；返程实车 0 趟。
- **带 OGM 的场地回归还没跑**（车没摆好）：`MAP: u/k`、A* 探针耗时都还是空。
- 定量：P_exit ≈ 56，返程未测 ⇒ S_bench ≈ 28。

本轮剩下的路线（§2.10 B）：回归单程 → 抬雷达/关旁路 → 双程 ×5 计时 →
OGM/MAP 与 A* 探针实测 → 决定 ICP 接不接 → 故障注入 → 计时视频。

硬约束（不得违反）：
- 编译 0 warning / 0 error：make -C Debug -j8 all
- 主机测试全过：tools\host_tests\run_tests.cmd（当前 60 419）
- 不许改 navigation/ 下两个组件的源码（各有 55895 / 3682 项自测）
- 不许用改编译选项的方式压警告
- 没有实测数据的，一律写「待实测」，不许编造数字
- 保持 8 线程架构；不碰 PA13/PA14（SWD）
- PC 侧只做离线可视化，不参与控制环（brief 明令）

参考资料（本机，仓库外，不入 git）：
- brief 原文：D:\嵌入式小车\EBU6470U_TeamProjectBrief_v2.pdf
  全文抽取：D:\嵌入式小车\_scratch\brief_full.txt
- 课程参考仿真：D:\嵌入式小车\course_materials\amr_sim\EBU6475_AMR_Python
  参数表与移植边界见 Docs/AMR_Project_Plan_CN.md §5.1
- tinySLAM 三篇论文、C1 主机 demo：course_materials\SLAM Materials、
  course_materials\RPlidarc1 Python Demonstration
- 队友的中文注释与 walkthrough：Core/Src 下 8 个文件 + README.md +
  Docs/CODE_WALKTHROUGH_CN.md；备份在 D:\嵌入式小车\_scratch\teammate_20261201\

上板前请先看 §3 的现场约定和 §5 的坑。
```

---

## 1. 现在是什么状态

| 项 | 值 |
|---|---|
| 工程 / 分支 | `D:\嵌入式小车\CodingDay_F446RE`，`part2` = `main` |
| HEAD | A 阶段提交（`feat(ogm)` → `feat(safety)` + 文档） |
| 构建 | 0 warning / 0 error，`text 143756 / data 128 / bss 87912` |
| 主机测试 | 69 / 196 / 18 / **153** / 48 / **95** / **113** / **64** / **42** / **44** / 55 895 / 3 682 = **60 419** |
| 板上固件 | **已烧 12-06 第八版**（`text 143868`，含 OGM 判边 + `PLAN:` + **蓝牙 `U` 旁路**）：蓝牙 `U` 已实测，遥测 flags `0→1→0`、COM8 `[guard] BYPASS ON`/`BP`/`bypass off`；静止基线 `blk 24–25/s`、`q0/8`、`T10 10.00/41/13`、`SAFE: none`、`MAP: --` |
| 实车证据 | 单程 2/2（11-28 夜，旧固件，约 70 s 手机秒表）；返程 0 趟；**新固件的场地回归未跑** |
| 队友组件 | `navigation/*` **HEAD 里一行未改**；工作区只剩 5 个 Core 文件的中文注释、`navigation/*` 注释、`tools/render_oled_layout.py` 删除、`Docs/CODE_WALKTHROUGH_CN.md` 未跟踪 |

### 1.0 2026-12-06 上板记录（B0 的一部分）

| # | 事 | 结果 |
|---|---|---|
| 1 | 首次 `-Probe` | **0.11 V，无目标**：板子没上电；用户上电后 3.25 V / STM32F446 |
| 2 | 烧第一版（`140244`） | 跑起来，但 `SAFE: h00000004 lidar-stale`，而 `blk 24/s` |
| 3 | 定位 | LiDAR 健康戳用 `osKernelGetTickCount()`，健康门控用 `HAL_GetTick()`；IMU 初始化让调度器晚 ~1.2 s 启动 ⇒ 年龄恒 >1000 ms |
| 4 | 修 + 烧第二版（`141556`） | `SAFE: h00000000 none` |
| 5 | 又发现 | OGM 更新挂在 `maze_guard_armed()` 上；场地靠 `u` 旁路 ⇒ **OGM 永远不建图** |
| 6 | 修 + 烧第三版（`143756`） | OGM 独立 `ogm_stream_arm()`；静止基线正常，**场地回归待跑** |

### 1.1 2026-12-06 A 阶段做了什么（都已提交）

| 提交 | 内容 | 主机测试 |
|---|---|---|
| `feat(ogm)` | 80×80 / 5 cm / int8 对数几率（+0.85/−0.40/±4.0）、Bresenham、无回波/自遮挡/过期、PGM/ASCII；与参考仿真同数据对照（1 格容差） | 90 |
| `feat(astar)` | 10 cm 池化、4 邻域、二叉堆、free=1/unknown=3、150 mm 膨胀；30 张随机图与独立 Dijkstra 最优代价完全一致 | 113 |
| `feat(icp)` | 点到点 + 最近邻 + 2D Kabsch 闭式、**里程计播种**、融合 α0.1 / 20 cm / 20° / 2 cm / 2° | 64 |
| `feat(filter+ogm)` | `sensor_filter` 尖峰/补洞/门限；**地图吃滤波、防撞门吃原始**；OGM 接进激光任务；`a` = A* 探针、`p` = 规划器开关；`MAP:` 字段 | 42 |
| `feat(safety)` | 四路 liveness、逐轮堵转、电池、事件锁存；`SAFE:` 第 8 行 | 44 |
| 文档 | `Docs/DWA_EQUIVALENCE_CN.md`、`Docs/FINAL_REPORT_OUTLINE_CN.md`、README/NEXT_SESSION 更新 | — |

**没有做的事（故意的）**：
- ICP **没接** Pose 任务（先测 WCET，R12）；
- A* **没接管** `maze_plan_leg`（D3：默认仍 `flood_nav`）；
- IWDG **没启动**（健康门控已就绪，等故障注入，R6）；
- 电池分压/物理急停**没接**（硬件没有）；
- DWA-lite **没写**（只有等效论证）。

### 1.2 2026-12-06 场地回归（**未完成，撞了两次**）

**11-28 成功那趟的路线**（`tools/logs/console_20261128_185544.txt`，41 腿，54 次观测）：

```
(1,5) →东→ (2,5) →东→ (3,5) →东→ (4,5) →东→ (5,5)
      →北→ (5,4) obs wall=W open=N   ← 对
      →北→ (5,3) →北→ (5,2) 死胡同 → 退 (5,3)
      →西→ (4,3) →北→ (4,2) →北→ (4,1) →东→ (5,1) 终点
```

**12-06 新固件回归**（旁路开）：
- 东行 4 格成功（每次差 11–13 mm），第 5 行西行 3 格成功，第 2 列北行 3 格成功；
- **(5,4) 第一次观测 `wall=N open=W`（与 11-28 相反）→ 向西撞墙**；退回后第二次又变回 `wall=W open=N`；
- **(2,2) 观测 `open=N`，实际北边有墙**，车在离墙 163 mm（车头 ~18 mm）处被急停；
- `SAFE` 全程 `none`，`blk 24–25/s`、`q0/8`，`T50` 54–57 ms（切片后从 72 ms 回来）；
- `MAP u` 平均 ~8.3 ms、最大 8.9 ms（仍远高于 150 µs 计划）。

**结论**：不是控制/地图/路线问题，是**单帧逐束投票在格角处会翻转**（README §5.3 M）。
上周在 (5,4) 恰好判对；这周第一次判反。**下一条边观测必须用 OGM，且只取格边中间 60%**，
否则同样的撞墙会复现。防撞门（抬雷达/关旁路）必须恢复为兜底。

**12-06 已修（待场地复测）**：
- `maze_observe_ogm()`：OGM 有效时不再逐束投票，改为沿格边**中间 60%**、边线 **±50 mm** 带采样；
  任一占据→WALL，全部空闲→OPEN，有未知→不投票。旧逐束投票保留为 OGM 未配置时的回退。
- `test_maze` 新增墙/空两个合成用例（153 项全过）；固件 `text 143868` 已烧。
- 防撞余量按要求从 `clearance 20 + range_error 30` 调到 **40 + 40 = 180 mm** 包络
  （`maze.c` 的 `s_guard_cfg`）。**旁路下不生效**，等抬雷达/关旁路后才兜底。
- **蓝牙控制（14:59 实测）**：`bt_send "U"` 两次 → 遥测 flags `0→1→0`；COM8 同步出现
  `[guard] BYPASS ON`、`L: ... BP`、`[guard] bypass off`。`G/M/S/Z/U` 全在 COM10，
  场地跑不再需要 USB；网页的旁路按钮/红色 pill 也能只用蓝牙帧工作。

> **已知的文档损伤（下次先修）**：`Core/Src/maze.c` 里的中文注释在 12-06 被一次
> PowerShell 的 `Get-Content -Raw | Set-Content`（GBK 解码）写成了乱码，已随提交进 HEAD。
> 原始注释的备份在 `D:\嵌入式小车\_scratch\teammate_20261201\comments_utf8.patch`；
> 恢复时以它为准，**不要再对 .c 文件用 PowerShell 整体读写**，只用编辑器/`git apply`。

### 1.2 队友留下的未提交内容（别丢）

- `Core/Src/{encoder,imu,motor,path,pose}.c`、`README.md`：**仍是纯中文注释**（未提交）。
- `Docs/CODE_WALKTHROUGH_CN.md`（未跟踪）。
- `navigation/*` 里的注释**仍未提交**——一旦提交，README 里"组件代码一行未改"的说法就不成立；
  要提交就先改那句话。
- 备份：`D:\嵌入式小车\_scratch\teammate_20261201\`。

> 注意：`Core/Src/{maze,lidar,app_rtos}.c` 的注释**已经**随 A 阶段提交（因为要改这三个文件），
> 这是有意的；其余 5 个文件的注释还在工作区。

---

## 2. 对照 brief：还差什么，以及本轮的排法

> 依据：brief 原文 §5 a–g、§7.2、§8、§9。**"差什么"按字面要求算**；
> 状态只认可观察证据（brief §8.2：没有充分证据的要求按未实现处理）。

### 2.1 §5 a) Sense

| 关键词 | 现在 | 差什么 | 量 |
|---|---|---|---|
| LiDAR + filtering | ✅ 驱动 + `sensor_filter`（尖峰/补洞/quality/距离） | **上板确认**滤波不改变块率、`quality 0` 的真实含义 | 0.2 天 |
| 编码器 input capture | ⚠️ QEP | 文档论证（D1）已写 | 文档 |
| MPU-6500 + filtering | ⚠️ DLPF + 零偏；软件 LPF 原语已测 | **A/B 后再接**（滞后 vs 噪声） | 0.2 天 |

### 2.2 §5 b) Think

| 关键词 | 现在 | 差什么 | 量 |
|---|---|---|---|
| ICP | ⚠️ 模块 + 64 项 | **接 Pose 任务**：第二份点云 + 100 ms 触发 + WCET 实测；>3 ms 就不接 | 0.5–1 天 |
| OGM | ⚠️ 模块 + 95 项 + 已接线 | **上板测每块耗时**（`MAP: u`，实测 8.3 ms 平均/8.9 最大）；**下一步：用 OGM 判格边（只取边中间 60%）替换单帧逐束投票**——这是撞墙的直接修复 | 1 天 |
| **格边观测** | ⚠️ 单帧 360 束逐束投票 | **在格角会翻转**（(5,4) 两次相反）；改成 `maze_observe_ogm()`：沿格边中间 60% 采样，占据→WALL、空闲→OPEN、未知→不投票；主机测试用合成 OGM | 1 天 |
| A* on OGM | ⚠️ 模块 + 113 项 + `p` 开关（默认 flood_nav）+ `a` 探针 | **上板**看路径/耗时；`p` 切到 A* 与 `flood_nav` 同场对比后再决定是否改默认 | 0.5 天 |
| 局部避障 | ⚠️ 论证 + 主机闭环 | **走廊放箱子**的实车对照（`Docs/DWA_EQUIVALENCE_CN.md` §6） | 0.5 天 |
| Start→Exit→Start | ⚠️ 单程 2/2 | **返程实车 + 计时** | 1 天 |

### 2.3 §5 c) Act —— 齐，只差核对

PWM 差速 + 闭环 + 跟踪都有实测。**驱动芯片型号仍没确认**（看丝印或量一下，5 分钟）。

### 2.4 §5 d) 实时架构 —— 强项

8 线程 / 3 队列 / 4 事件位、优先级继承 11→13、三种队列策略。**新增 OGM 后要复查
`blk`/`q`/`MAP: u`**：OGM 每块耗时如果吃掉块周期，就是 R12 的变体。

### 2.5 §5 e) UI —— 差两个硬件件

OLED ✅（**别再改样式**）；按键 ✅ 但**不是 ADC**；"mode" 没有独立键；**电位器未实现**。
论证或补硬件，1–2 天。

### 2.6 §5 f) 安全

`safety.c` 已有健康门控/堵转/电池/锁存 + 44 项；1 Hz `SAFE:` 行。
**还差**：IWDG 启动、电池分压、物理急停、**故障注入四连**（这是视频素材）。

### 2.7 §5 g) 验证与监测

12 组主机测试 60 419 项；**缺**：返程实车、故障注入、逻辑分析仪截图。

### 2.8 §7.2 基准

场地 5×5 已搭；**隔墙是否逐格对 brief Figure 4 未核对**；单程 ≈70 s（手机秒表）；
返程未测；无正式计时视频。

### 2.9 §8 交付物

| 交付物 | 状态 |
|---|---|
| 8.1 技术文档 ≤20 页 | **骨架**：`Docs/FINAL_REPORT_OUTLINE_CN.md` |
| 8.2 产品视频 | ❌ |
| 8.3 计时视频 | ❌ |
| 8.4 代码 ZIP | 代码就绪，ZIP 未打；要声明 "adapted from the module's reference simulation" |
| 8.5 周志 | ❌ |

### 2.10 本轮怎么排

**A. 不上板（已完成，保留作记录）**

| # | 事项 | 状态 |
|---|---|---|
| A1 | `ogm.c` + 90 项 + 参考对照 | ✅ |
| A2 | `astar.c` + 113 项 + Dijkstra 对照 | ✅ |
| A3 | `icp.c` + 64 项 | ✅（未接 Pose） |
| A4 | DWA 等效论证 | ✅（验收待实测） |
| A5 | LiDAR 滤波 + IMU LPF 原语 | ✅ |
| A6 | `safety.c` + 44 项 + 接线 | ✅（IWDG 未启动） |
| A7 | 20 页骨架 | ✅ |

**B. 集中一天上板（下一步，按此顺序）**

| # | 事项 | 验收 |
|---|---|---|
| B0 | ~~烧新镜像~~ **已烧第三版并修掉 2 个上板 bug**；剩**跑一趟单程确认没有回归** | 单程仍能到终点；`blk 24/s`、`q0/8`、`T10` 正常；`MAP:` 从 `--` 变 `on` |
| B1 | 抬雷达 40–50 mm（>200 mm 高，刚性） | `scan_dump` 360° 无 <250 mm 回波 |
| B2 | 关 `u` 旁路，确认 `G 0 400` 不被误拦 | 1 Hz 行尾无 ` BP` |
| B3 | 核对 brief 第 8 页 Figure 4 与场地隔墙逐格一致 | 拍照对比 |
| B4 | WP0：推车 1 m、卡尺量轮距、刹车距离表（100/150/200/250 mm/s） | 表 + 替换防撞初值 |
| B5 | **双程实车 ×5**：`tools\maze_trip.cmd`，第二趟必须 `[maze] map: … carried over` | 5 组时间 + 成功率 |
| B6 | **OGM/MAP 实测**：跑一趟后看 `MAP: on k…/… o… u…`；`u` 是否 <150 µs；`k` 是否随行走增长 | 数字入 README，不达标就每 2 块更新一次 |
| B7 | **A\* 探针**：跑过一趟后按 `a`，记 `[astar]` 的 pts/cells/expanded/mm/us；与 `flood_nav` 同图对比 | 路径合理、耗时 <20 ms |
| B8 | **ICP 决定**：先只测 `icp_match` 的 WCET（可临时在 `a` 旁边加 `p` 键，或用台架），>3 ms 就不接 | 接 / 不接，写清楚 |
| B9 | 故障注入四连（拔雷达/卡轮/低压/急停）+ 逻辑分析仪截图 | 每次都受控停车、`SAFE:` 原因可见 |
| B10 | 计时视频（计时器 + 车号同框、不剪辑） | 满足 §8.3 |

---

## 3. 现场约定（错了后面全错）

### 3.1 摆车

`MAZE5`：**前进 = row 减 1，右手 = col 加 1**。起点 `(1,5)`、终点 `(5,1)`。
车放**起点格正中**（离两面外墙各 350 mm），**车头朝北**；偏差必须 ≤120 mm（`MAZE_OBS_BAND_MM`）。

### 3.2 上电

**上电后 2 秒车必须完全静止**（陀螺零位标定）。被碰会得到几度/秒的脏偏置。

### 3.3 面板四键（**别按标签猜**）

从下往上（模块横放时就是左→右）：

| 位置 | 丝印 | 状态页 | 配置页 |
|---|---|---|---|
| 第 1 | `米` | — | 值 **+1** |
| 第 2 | `#` | **急停** | 切下一个字段 |
| 第 3 | `↓`（横放印 `←`） | **开始**（去 exit 格） | 校验 → 保存 → 开始 |
| 第 4 | `↑` | **回原点**（去 start 格，**地图保留**） | 值 **−1** |
| 第 3 长按 1 s | | **进配置页** | **取消** |

**`↑` 不是确认键**；按键要按满 0.4 s。

### 3.4 位姿清零与地图

- 面板两键都**不清零位姿**（往返正好要这样）；
- **每一趟新摆车之前必须清零，而且此时必须清图**：
  `tools\maze_run.cmd "5 1"`（自带 `Z`）或 `tools\console_key.cmd "c:400"`；
- **往返中间不要 `Z`/`c`**，否则返程重新探索。**OGM 也一起被清**（同一个原点）。

### 3.5 USB / 蓝牙

| 用途 | 走哪 |
|---|---|
| 发命令（`Z`/`M`/`S`） | 蓝牙 COM10 |
| **`[maze]` / `[guard]` / `[ogm]` / `[astar]` / 1 Hz 日志** | **USB COM8（只有这里出）** |
| 位姿 + 360 束（`scan_dump`、`maze_trip` 的计时） | 蓝牙 COM10 |

- **拔 USB 不复位**；**插回 USB 会复位**（计数器/位姿/地图/OGM 都清、配置从 flash 重读）。

---

## 4. 关键参数（改之前先看这里）

| 项 | 值 | 位置 |
|---|---|---|
| 巡航速度 | `PATH_V_MAX_MM_S = 120` mm/s | `Core/Inc/path.h` |
| 转弯最低速 / 航向 P / 偏航上限 | 40 mm/s / 2.0 / 90 °/s | 同上 |
| 原地转阈值 / 到达半径 / 路点间距 | 45° / 30 mm / 100 mm | 同上 |
| 自遮挡半径 | `MAZE_SELF_RANGE_MM = 150` mm | `Core/Inc/maze.h` |
| 观测带宽 / 横向窗 / 最少票数 | 120 mm / 0.4 格 / 3 | 同上 |
| 同格被拒几次封格 / 整趟上限 | `MAZE_FAIL_LIMIT = 3` / `MAZE_MAX_ABANDONS = 12` | 同上 |
| 单腿超时 | `MAZE_LEG_TIMEOUT_MS = 20 000` | 同上 |
| 跨趟地图 | 32×32×4 边 × 2 bit = 1 024 B | `Core/Src/maze.c` |
| 防撞判据 / 判定耗时 | 轮轴前 45 mm 为心、半径 150 mm / 实测 18–24 ms | `maze.c` + 1 Hz `G:` |
| **OGM** | 50 mm、80×80、`+17/−8/±80`、占据 ≥+13 | `Core/Inc/ogm.h` |
| **A\*** | 100 mm、40×40、4 邻域、free 1 / unknown 3、膨胀 3 OGM 格 | `Core/Inc/astar.h` |
| **ICP** | 120 点、8 迭代、关联门 500 mm、α0.1 / 200 mm / 20° / 20 mm / 2° | `Core/Inc/icp.h` |
| **滤波** | 近尖峰 200 mm、远尖峰 500 mm、补洞 150 mm、quality≥1 | `Core/Inc/sensor_filter.h` |
| **安全** | 控制/位姿 100 ms、雷达 1000 ms、IMU 500 ms、堵转 40%/5 rpm/500 ms、电池 6400 mV/1 s | `Core/Inc/safety.h` |

---

## 5. 上板必踩的坑（按出现频率）

| # | 现象 | 根因 | 处理 |
|---|---|---|---|
| **1** | 车走两格就 `no route` | 观测把某条边判错 | 看 `[maze] obs @c,r wall=… open=…`，用 `tools/host_tests/obs_votes.py` 复算 |
| **2** | 车完全按错误方向跑 / 起点终点像反了 | **flash 里的地图参数被改**（sector 7，**烧录不覆盖**） | 看开机横幅 `[ui] cfg …`；用面板配置页改回并存盘 |
| **3** | 航向偏几十度、地图整个拧 | 上电 2 s 内被碰 | 断电重启，手离开车 |
| **4** | `[guard] veto` 且 `ey 0` 一动不动 | 车体自遮挡 >150 mm，或真障碍 | `scan_dump` 看最近回波；正解抬雷达 |
| **5** | `blk0`、`p0` | 雷达没供电/没转/线松 | 看雷达转不转；量 5 V；TX→PC11、RX→PC10 |
| **6** | `imu=-1`、`IMU: 0/s` | IMU 冷启动没抓住窗口 | 断电重启，静止 2 s；`SAFE:` 会显示 `imu-stale`（预期） |
| **7** | `I2C: err` 涨 + `IMU` 掉到 20/s | 堵转 → 电压跌落（撞墙后） | 按 `#` 急停；别顶着墙 |
| **8** | 位姿不对、起点错 | 面板不清零，车被搬过 | 用 `maze_run.cmd`；搬过车就别指望旧图 |
| **9** | 第二趟 `[maze] map: … starts empty` | 中间发过 `Z`/`c`、插过 USB、或改了格数/起点/朝向 | 往返只发 `M` |
| **10** | 改了 `.c` 后 `gcc` 报 `stray '\357'` | PowerShell 写进了 BOM | 仓库是 **UTF-8 无 BOM + CRLF** |
| **11** | 车上跑的是别人的固件 | 换过工程/烧错 ELF | 烧完必看横幅三行与 `[1s] T10/T50/SAFE` |
| **12** | **新镜像里 `MAP: --`** | 还没跑过迷宫（OGM 只在迷宫 run 里配置/更新） | 先跑一趟 `M`；或 `[ogm] window` 没打印说明 `maze_begin` 失败 |
| **13** | **`MAP: u` 很大、`blk` 掉、`q` 涨** | OGM 每块耗时吃掉块周期 | 先减半（每 2 块更新一次），再降分辨率；**别先动控制参数** |
| **14** | **按 `a` 说 "no OGM yet"** | 没跑过迷宫 / 刚复位 | 先跑一趟（哪怕被防撞门拦下，OGM 也在建） |
| **15** | **`SAFE: h…` 非 0** | 有任务/传感器掉线；`imu-stale` 在没接 IMU 时是正常的 | 看 `ev` 哪一路在涨；`imu-stale` 若 IMU 真没接，先 `safety_require_imu(0)` 或接好 |
| **16** | **`objects.list` 里没有新 .o，链接报 undefined** | `Debug/` 是生成的、被 gitignore；CubeIDE 刷新才重建 | 在 CubeIDE 里 Refresh/rebuild，或手工补 `ogm/astar/icp/sensor_filter/safety` 五个 .o |

---

## 6. 命令速查

```powershell
# 构建（先加工具链到 PATH）
$env:PATH = "D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin;D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin;" + $env:PATH
make -C Debug -j8 all
```

```cmd
tools\host_tests\run_tests.cmd        :: 全部自测（69/196/18/153/48/95/113/64/42/44/55895/3682）
tools\banner.cmd                      :: 复位 + 读横幅（不烧录）—— 上电第一件事
tools\flash_and_monitor.cmd           :: 烧录 + 校验 + 抓 15 s
tools\serial_console.cmd              :: 实时 1 Hz 终端（**日志只在这里出**）

tools\maze_trip.cmd                   :: **往返一趟并计时**（Z → M 5 1 → 等停 → M 1 5 → 等停）
tools\maze_run.cmd "5 1"              :: 清零 + 单程 M <列> <行>（自带 Z，会清图）
tools\bt_send.cmd "M 1 5"             :: 单条命令（**不 Z**，地图保留 = 返程）
tools\bt_run.cmd "0 400"              :: 清零 + G <x> <y>
tools\scan_dump.cmd                   :: 读 360 束（离线诊断，只读）
tools\console_key.cmd "c:400"         :: 脚本化发单键 "键[:等待ms]"
tools\console_key.cmd "u:700"         :: 切防撞门旁路（危险；1 Hz 行尾出现 BP）
tools\bt_link_check.cmd               :: 链路是否活着（~7500 B/s）
```

控制台按键：`s` 停雷达 · `g` 重启雷达 · `f/b` 两轮正/反 · `l/r` 单侧 · `x` 停 ·
`c` 清零位姿**+清图+清 OGM** · `e` 读编码器 · `i` 优先级继承演示 · `d` I2C 扫描 ·
`k` 按键探测 · `m` 迷宫跑 · **`a` A\* 探针（只规划不驱动）** · **`p` 规划器开关（flood_nav ↔ A\*）** · `u` 防撞门旁路（UNSAFE） · `h` 帮助。

---

## 7. 已知限制（诚实的清单）

| 项 | 状态 |
|---|---|
| **新镜像已上板，场地回归未跑** | 静止基线正常（`SAFE none`、`blk 24–25/s`、`MAP --`）；OGM 每块耗时、`MAP: u/k`、A* 探针耗时、带 OGM 的单程/双程全部**待实测**（车没摆好） |
| **ICP** | 模块 + 测试；**未接 Pose**（先测 WCET） |
| **A\*** | 模块 + `p` 开关（默认 flood_nav）+ `a` 探针；**未在场地对比** |
| 局部避障 | 只有"停/记墙/重规划"；DWA-lite 未写；走廊放箱对照**待实测** |
| **返程实车** | **0 趟**（已实现 + 主机闭环） |
| 防撞门 | 场地跑仍靠 `u` 旁路；抬雷达未做 |
| 自遮挡过滤的盲区 | 真实障碍 <150 mm 看不见 |
| 防撞判定耗时 | 18–24 ms |
| IWDG / 电池 / 物理急停 | 逻辑有，硬件/启动没有 |
| 基准成绩 | **无正式成绩**；70 s 是手机秒表 |
| **整趟未完成（12-06）** | 单格/多格直行都成，但拐角边观测翻转导致两次撞墙（人工急停）；没有双程成绩 |
| **速度** | `PATH_V_MAX_MM_S = 120`；实测单格约 4–6 s（~110–120 mm/s）。其他组看起来更快；**提速是 WP0**：先台架测电流/打滑，再改 `path.h` + PID，目标 200–250 mm/s，不要先改速度再标定 |
| 轮距 130 mm | 仍是**假定值** |
| 雷达零角/手性 | ≲10° / CW 已实测两次 |
| 交付物 | 技术文档只有骨架；视频/计时/ZIP/周志未做 |

---

## 8. 文档地图

| 文档 | 内容 |
|---|---|
| `README.md` | 总览、逐条完成度、1 Hz 八行、已知限制、仓库结构 |
| `Docs/AMR_Project_Plan_CN.md` | 方案与排期：WP0–WP9、D1–D10、§5.1 参考仿真、R1–R13、§7 验证、§8 分镜、§10 裁剪 |
| `Docs/BRIEF_COMPLIANCE.md` | 对照 brief 的审计（停在 11-29；缺口以 README §2 为准） |
| **`Docs/DWA_EQUIVALENCE_CN.md`** | 局部避障"DWA 或等效"的论证、对照表、验收实验、DWA-lite 设计 |
| **`Docs/FINAL_REPORT_OUTLINE_CN.md`** | 20 页技术文档骨架：每节写什么、证据在哪、哪些待测 |
| `Docs/ISSUE_LIDAR_SELF_OCCLUSION.md` | 自遮挡单页说明（抬雷达的由来） |
| `Docs/PANEL_KEYS_GUIDE.md` | 面板操作手册 |
| `Docs/TEAMMATE_CHANGES_2026-11-28.md` | 给导航组件作者的说明 |
| `Docs/CODING_STANDARDS.md` | 代码规范 |
| `tools/host_tests/README.md` | 每组主机测试证明什么、**参考仿真对照怎么跑** |
| **`pc_app/dashboard.py` + `pc_app/README.md`** | **实时仪表盘**：本地 OGM + 360 点云 + 位姿/轨迹 + 链路状态；只读遥测。无车演示 `pc_app\run_dashboard.cmd --sim` |
| `course_materials\amr_sim\EBU6475_AMR_Python` | 参考仿真（算法核 `embedded_algorithm.py`） |

---

## 9. 一句话

**A 阶段把"认知层是空的"这件事补上了：OGM 已实时建图，A\*/ICP 都有主机测试和明确的接线点，
滤波与安全件也进了固件。但新镜像还没上板，所以这些都还是"主机上成立"。**
下一步不是再写代码，而是**集中一天把 B0–B10 做完**：烧镜像回归单程 → 抬雷达关旁路 →
双程 ×5 计时 → 看 `MAP:`/按 `a` → 决定 ICP 接不接 → 故障注入 → 计时视频。
