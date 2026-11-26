# EBU6470U 团队项目 —— 全嵌入式 2D-LiDAR 自主移动机器人（AMR）

**最终目标**：在 NUCLEO-F446RE（STM32F446RE）上跑完整的 **Sense → Think → Act** 流水线——
雷达感知、定位、建图、规划、避障、闭环电机控制**全部在板上完成**，不允许任何 PC 侧运行时计算——
并在 **5×5 / 每格 70 cm 的未知迷宫**里自主完成 **Start → Exit → Start**。

| 项目 | 内容 |
|---|---|
| 评分构成 | **80% 定性**（CDIO：Conceive 10 / Design 10 / Implement 20 / Operate 40 / Reflection 10 / Teamwork 10）+ **20% 定量**（基准性能） |
| 性能基准（§7.2） | 两趟各 **≤120 s**；**≤30 s** 拿满分。归一化：`P = clamp(100·(120−T)/90, 0, 100)`，`S_bench = 0.5·(P_exit + P_return)` |
| 交付物（§8） | ≤20 页技术文档 · ≤10 min 产品视频 · 无剪辑计时视频 · 代码 ZIP（含本 README）· 每周进度日志 |
| 关键约束 | 地图**未知**、Start/Exit 坐标**预给**；每个声称实现的要求都必须**有可观察的演示证据** |

**现在到哪一步**：底盘、实时骨架、雷达感知、闭环控制、以及"格网规划 + 雷达防撞 + 车载参数配置"
已经实现，并有实测/主机测试证据；**认知层（ICP / OGM / A\* / DWA / 双程任务）尚未开始**，
而它恰好是 40 分 Operate 的主体。逐条对照见 §2，完整计划见
[`Docs/AMR_Project_Plan_CN.md`](Docs/AMR_Project_Plan_CN.md)。

*English: [README.en.md](README.en.md)*

---

## 1. 项目要求（brief §5，读出人话）

| 组 | 要求 | 关键点 |
|---|---|---|
| **a Sense** | 2D 雷达 via UART（含滤波/预处理）；编码器 via Timer（里程计 + 闭环）；MPU-6500 via I2C（含滤波） | 传感器数据要**可观察**，而不只是"接上了" |
| **b Think** | 位姿 `(x,y,θ)` + **ICP 扫描匹配**修正漂移；**2D 占据栅格地图 OGM**（考虑分辨率/内存/边界）；**A\* on OGM**；**局部避障（DWA 或等效）**；未知迷宫 **Start→Exit**，再用地图 **Exit→Start** | 这一组是 40 分 Operate 的主体 |
| **c Act** | MC520 + AT8236，PWM 差速；轮速闭环 + 轨迹跟踪 | |
| **d 实时** | Sense→Think→Act 集成；中断 + DMA；FreeRTOS 任务/优先级/队列/同步 | 要有**实测**数字，不是"用了 FreeRTOS" |
| **e UI** | OLED via I2C；**按键 via ADC**（启动/回原点/急停/模式）；**电位器**；蓝牙遥测 | 每个件都要演示到 |
| **f 安全** | 故障检测 + 安全停车 + 急停 + 受控关断 | 雷达/电机/导航/通信失效都要覆盖 |
| **g 验证** | 对 §5 逐条验证；逻辑分析仪等监测工具 | "没有证据 = 未实现" |

---

## 2. 当前完成度（对照 brief §5）

图例：✅ 有实现且**有证据**　⚠️ 部分　❌ 未开始

| §5 | 要求 | 状态 | 证据 / 缺口 |
|---|---|---|---|
| a | LiDAR via UART + 预处理 | ✅ | `lidar.c`：双缓冲 DMA、5 字节帧校验、invalid/no_return 计数、360 格滚动图 + **每束时间戳**。缺：离群/中值滤波、quality 未用 |
| a | 编码器 + 里程计 + 闭环 | ✅ | TIM1/TIM8 **硬件 QEP** + 3 µs 滤波；`pose.c` 里程计；`motor.c` 双轮 PID。文档里说明了"QEP 替代 input capture"的理由 |
| a | MPU-6500 + 滤波 | ⚠️ | 已配 DLPF（CONFIG=0x03），陀螺 Z 作航向；**缺零漂标定与软件低通** |
| b | 位姿 + **ICP 扫描匹配** | ❌ | 现在只有"陀螺航向 + 轮式位置" |
| b | **OGM 占据栅格** | ❌ | 只有 360 束极坐标图 + 当前格四边观测 |
| b | **A\* on OGM** | ❌ | `flood_nav` 是格图 BFS（有 55 895 项测试），但不是 A\*、不在 OGM 上 |
| b | 局部避障（DWA 或等效） | ⚠️ | `lidar_guard` 是**安全门**（放行/停），不是轨迹采样避障 |
| b | 未知迷宫 Start→Exit→Start | ❌ | 地图按已知 3×3 十字铺出，且每趟重新初始化；无返程 |
| c | 电机 PWM 差速 | ✅ | TIM2/TIM4 H 桥（驱动芯片型号待核） |
| c | 轮速闭环 + 轨迹跟踪 | ✅ | 10 ms 一圈，实测 WCET **11 µs** |
| d | Sense→Think→Act 集成 | ✅ | 8 线程 / 3 队列 / 4 事件位，见 §4 |
| d | 中断 + DMA | ✅ | USART3 雷达双缓冲 DMA、UART5 蓝牙 RX DMA、USART2 日志 TX DMA、TIM6 中断→信号量 |
| d | FreeRTOS 任务/优先级/队列/同步 | ✅ | 优先级顺序有编译期断言；优先级继承**实测 11→13** |
| e | OLED via I2C | ✅ | 分页状态屏；配置页按页刷新，持锁可控 |
| e | 按键（启动/急停/模式）+ **地图参数输入** | ⚠️ | **已实现**：四键轮询、配置页、flash 存储（`buttons.c`/`menu.c`/`ui_config*.c`，主机 48 项）。**实车未验**；"回原点"还没接 |
| e | 电位器 | ❌ | 引脚预留 PA7/ADC1_IN7，未实现 |
| e | 蓝牙遥测 | ✅ | 7.5 kB/s 二进制帧 + PC 控制台 |
| f | 故障检测 + 安全停车 | ⚠️ | 有：雷达否决、`S`/`Z`、腿超时、串流看门狗、栈/堆钩子、计数器。缺：IWDG、堵转、电池监测、物理急停；**防撞门目前只在迷宫模式启用** |
| g | V&V + 监测 | ⚠️ | 有：7 组主机测试、1 Hz 诊断行、DWT 计时、台架工具。缺：认知层功能的验证、实车迷宫 0 趟、逻辑分析仪证据未入仓库 |
| §7.2 | 5×5 / 70 cm / ≤120 s | ❌ | 场地是 3×3 胶带十字；航速 120 mm/s；无返程；无计时数据 |

**一句话**：**a / c / d 已经能交付**，e 的按键与配置做到能用的程度，
**b 整层还是空的**——而这正是 Operate 40 分的主体，也是下一步的全部工作。

---

## 3. 现在能做什么（可演示）

### 3.1 三条命令通道，同一条管线

```
蓝牙文本命令（G/M/S/Z）   ─┐
面板四键（开始/急停/配置）  ─┼→ Q_Cmd → PathGen → Q_Path → PID+Motor → PWM
控制台按键（s/g/f/b/l/r/x/c/e/i/d/k/m/h） ─┘
```

| 命令 | 作用 | 例 |
|---|---|---|
| `G <x_mm> <y_mm>` | 轴对齐两段（先 y 后 x）到绝对坐标 | `G -700 700` |
| `M [<列> <行>]` | 让 `flood_nav` 规划到某个格；**不带参数 = 用面板里存的地图参数** | `M 2 1` |
| `S` / `Z` | 停车 / 停车 + 位姿清零 | `S` |
| 面板 `OK` 短按 | 用存好的参数开始一趟 | — |
| 面板 `SEL` 短按 | 急停（等同 `S`） | — |
| 面板长按 `OK` | 进入地图参数配置页 | — |

### 3.2 车载地图参数（OLED + 四键）

场地几何不再是编译期常量：格数、格边长、起点格、初始朝向、终点格可以在车上改，存进 flash，
断电重启仍在。`M` 不带参数时就跑这套参数，所以**蓝牙和按键完全同一条路径**。

```
+---------------------+
|CFG MAZE5 5x5        |  第 0 行：预设 + 网格
|>PRESET MAZE5        |  第 1–5 行：可滚动窗口，'>' 是选中项
| COLS   5            |
| ROWS   5            |
| CELL   700mm        |
| START  1,5          |
|SEL  -/+  OK=GO      |  第 7 行：常驻键位图例
+---------------------+
```

- **只能输入参数，不能输入墙**：brief 说地图未知、必须自主探索，墙只能由雷达在线观测。
- 键位没标定也能用：控制台敲 `k` 进入探测模式，按任意键会打印
  `[btn] raw 1111 pressed: none | stable 1111`，据此确认哪个焊盘是哪个功能。
- 配置存在最后一个 flash 扇区的**追加日志**里（每条 24 B + CRC32），保存只写 6 个字；
  扇区满（约 5400 次）才擦一次，避免 1–2 s 的整机停摆。

### 3.3 其他可现场展示的

- **1 Hz 诊断块**（7 行，见 §8）：周期/抖动/WCET、队列深度、栈余量、失败计数器。
- **优先级继承演示**：控制台按 `i`，实测持锁者优先级 11→13（mutex）vs 11（二值信号量）。
- **台架工具**：`bench_p0 -Test symmetry/battery`、`bt_link_check`（证明链路字节率）、`nav_run`。
- **PC 侧**：点云窗口（`pc_app/`）与遥控台（`demo\demo_ui.cmd`）——**只做离线可视化，不参与控制**。

---

## 4. 系统架构

```
   BT COM10 --"G 0 1400\n"--> UART5 --DMA1_S0--> bt_rx.c --信号量--> BT RX 任务
   面板四键 --轮询(50 ms)--> buttons.c --> menu.c --校验/存储--> Q_Cmd（8 B）
                                                                        │ Q_Cmd（4×8B，满则覆盖最旧）
                                                                        v
                                                                  PathGen 任务
                                                    G：写死的轴对齐两段 │ M：flood_nav 规划
                                                                        │ Q_Path（16×8B，生产方阻塞）
                                                                        v
  TIM1/TIM8 硬件 QEP --> Pose 任务 -------------------------------> PID+Motor 任务（10 ms）
  MPU-6500 --I2C1（互斥量）--> imu.c 陀螺 --> pose.c                     │ 防撞门：非 ALLOW 就不写电机
                                                                        v
                                                              TIM4 / TIM2 H 桥 --> 左右轮

  RPLidar C1 --USART3 + DMA（循环 2×1024 B）--> lidar.c --> Q_Lidar（8×12B，满则丢）--> 激光任务
                                                  │ 360 格滚动图 + 每束时间戳
                                                  v  每块一次（~22 ms，仅迷宫模式）
                                            lidar_guard_evaluate → 判定 + 时间戳
  遥测与 OLED/按键：50 ms 任务；1 Hz 状态块、二进制帧、分页刷新、配置页（每拍最多刷 3 页）
```

**为什么防撞在激光任务里算、控制任务只读结论**：`lidar_guard_evaluate()` 要扫 360 个方向、
且是双精度（这块 FPU 只有单精度，双精度走软浮点）。控制任务现在是 11 µs / 10 ms，把它塞进去
等于拿**已测的余量**换**没测的耗时**。激光任务本来就拥有 360 格图（快照不用临界区）、22 ms 一块，
算完只发布一个 32 位判定 + 时刻；10 ms 任务每拍读一次，**判定过期和不通过一样处理：停车**。

**8 个线程**（Cortex-M 上数字越大优先级越低；`app_rtos.h` 是权威副本）：

| # | 线程 | 优先级 | 栈(B) | 周期/触发 | 职责 |
|---|---|---|---|---|---|
| 1 | `pidMotor` | 40 | 1024 | 10 ms | PID + 电机输出 + 防撞门 |
| 2 | `imuAcq` | 37 | 1024 | TIM6 信号量 | MPU-6500 采样（任务上下文，跨总线互斥量） |
| 3 | `pose` | 36 | 768 | 10 ms | 里程计 + 陀螺航向 |
| 4 | `lidarProc` | 34 | 2048 | `Q_Lidar`（100 ms 守卫） | 解析 360 束 + 防撞判定 |
| 5 | `pathGen` | 30 | 1536 | `Q_Cmd` / 腿结束 | 路点生成 / 迷宫规划 / 任务 |
| 6 | `btRx` | 28 | 768 | UART5 信号量 | 蓝牙命令解析 |
| 7 | `btTx` | 22 | 1024 | 50 ms | 遥测发送 + 控制台按键 |
| 8 | `oled` | 20 | 2048 | 50 ms | 显示、按键轮询、配置页、1 Hz 块 |

**3 个队列，每个的溢出策略都不同**（外加 4 个事件位：`STOP`/`NEW_PATH`/`LEG_DONE`/`BLOCKED`）：

| 队列 | 深度 | 消息 | 满了怎么办 |
|---|---|---|---|
| `Q_Lidar` | 8 | 12 B 块描述符 | **丢弃**，计 `ql` |
| `Q_Cmd` | 4 | 8 B 命令 | **覆盖最旧**，计 `qc` |
| `Q_Path` | 16 | 8 B 路点 | **生产方阻塞** 50 ms，计 `qpt` |

**规划与防撞是怎么接进来的**（协作者提供的两个纯 C11 模块，**一行没改**）：

```
navigation/flood_nav     格网寻路（≤32×32，BFS 距离场 + 连续前瞻）
navigation/lidar_guard   360 束防撞判定（包络 + 刹车距离 + 数据新鲜度）
        ↕  只通过一个适配层
Core/Src/maze.c          位姿↔格网变换、45 mm 车心/轮轴补偿、格边观测投票、防撞喂数据
Core/Src/ui_config.c     地图参数（预设/校验/CRC）；ui_config_store.c 负责 flash
```

适配层无 HAL、无 RTOS，因此 `maze.c`、`menu.c`、`ui_config.c` 都能在 PC 上测——这是"组件可替换"
与"逻辑可验证"同时成立的原因。

---

## 5. 已实现的子系统与工程证据

### 5.1 实测数据（Part 2 阶段，仍在有效）

原始日志在 [`tools/logs/`](tools/logs)，每个数字都能 grep 到。

| 指标 | 实测 | 字段 |
|---|---|---|
| 电机任务 周期 / 抖动 / WCET | **10.00 ms / 42 µs / 11 µs**（预算 700 µs） | `M: per/jit/wc` |
| 周期任务超时 | **0** | `ov m0 p0` |
| IMU 采样率 | **100 /s**（TIM6 中断→信号量驱动） | `IMU:` |
| I2C 最长持锁 | **2.4 ms**（面板在线；不接 1.5 ms） | `hold` |
| 激光流水线 | **24–25 块/s**，`Q_Lidar` 峰值 0/8 | `blk` / `q` |
| 堆占用 | **17 104 / 32 768 B** | `H:` |
| 蓝牙链路 | 60 s 内 6 段 **7486–7527 B/s**，无空档 | `bt_link_check -Loop` |
| 左右轮对称性 | R/L **1.03 / 1.14**（修编码器滤波前 1.80 / 4.74） | `bench_p0 -Test symmetry` |
| 优先级继承 | 持锁者 **11 → 13**（mutex）/ **11**（二值信号量） | 按 `i` |
| 镜像 | `text 124 128 / data 128 / bss 67 000`（128 KB RAM） | `arm-none-eabi-size` |

> 这些是**平台能力**的证据（d 组与 Implement 20 分），不是本项目性能基准的成绩——
> 基准要等双程任务跑出来（§9）。

### 5.2 主机测试（不需要硬件，一条命令）

```cmd
tools\host_tests\run_tests.cmd
```

| 组 | 项数 | 覆盖 |
|---|---|---|
| 协议 | 65 | `G/M/S/P/Z/?` 语法、越界、粘包、`M` 的格号 1..32 |
| 路径 | 196 | 路点几何、跟踪律、容量拒绝 |
| 里程计 | 18 | 正负号约定、陀螺回退、原地转不平移 |
| 导航适配层 | 57 | 位姿↔格网、45 mm 补偿、格边观测投票、防撞映射 |
| 地图参数/菜单 | 48 | 预设、10 条拒绝规则、精确屏显文本、滚动、动作 |
| `flood_nav` 组件 | **55 895** | 100 张随机地图对照独立 BFS、21 趟在线揭墙、32×32 |
| `lidar_guard` 组件 | **3 682** | 偏心车壳、转向扫掠、逐束缺测/过期、120 条刹车轨迹 |

### 5.3 重写就会复现的八个坑（真板抓到的）

每一个都在真板子上定位过，修法丢了就会原样回来。完整过程在报告 §11。

| # | 症状 | 根因 | 修法 |
|---|---|---|---|
| A | 打印 7 个横幅后整车假死，TIM7 还在跳 | 栈溢出钩子设 BASEPRI=0x50，屏蔽不掉优先级 0 的 TIM7 | 栈 512→1024、1024→2048 |
| B | `G` 生成了路点但车不动 | `osEventFlagsWait` 无事件返回 `0xFFFFFFFD`，`& 1` 被当成 STOP | 先判 `flags & 0x80000000` |
| C | 按 `f` 右轮倒转，车原地打转 | 电机在 PB6/PB7 但装的是右轮，且极性反 | `board_pins.h` 两组对调，保留 `RIGHT_INVERT` |
| D | 速度只有目标的 28 % | 积分限幅 120×ki0.15 = 量程的 2 %，积分等于禁用 | kp/ki/限幅一起重整定 |
| E | `G` 之后队列立刻空了 | 测试脚本晚到的 `S` 清掉了刚生成的路径 | 发完命令等送达再关串口 |
| F | 右轮正转 0.5×、反转 4.7× | QEP 输入滤波 190 ns，碳刷噪声被当边沿 | `encoder.c` 改 3 µs |
| G | 1.4 m 的路 1.2 s 就判"完成" | `PATH: g/r` 是开机累计值，不是本趟进度 | `QP == 0` + 位姿在目标附近 |
| H | 冷启动后 `imu=-1`，航向退回轮式，`iw` 每秒 +10 | IMU 初始化只给 5×20 ms，MPU-6500 需要约 100 ms 稳定供电 | 重试到约 1 s；TIM6 无条件启动 |

### 5.4 协作者提供的两个组件（原样保留）

| 组件 | 内容 | 验证 |
|---|---|---|
| `navigation/flood_nav` | 格网寻路：`init/observe/set_location/next`；外围墙、内部未知、前瞻目标、BFS 有界（最多 1024 次出队） | 自带 55 895 项；**代码一行未改** |
| `navigation/lidar_guard` | 防撞判定：360 束、`ALLOW/STOP_OBSTACLE/STOP_COVERAGE/STOP_STALE/ERR_ARGUMENT`，含反应时间与刹车距离 | 自带 3 682 项；**代码一行未改** |

两个组件当初是"能编译、能测、但不在构建里"的独立模块（见各自的 `README.md`，以及 git 历史里的
`README_NEW.md`）。接入时只做了三件事：**加进构建**、**写适配层**、**把它们的语义讲给控制器听**。

---

## 6. 编译

`make` 不在 `PATH` 里，先把 CubeIDE 的工具链加进去：

```powershell
$env:PATH = "D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin;D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin;" + $env:PATH
```

```cmd
make -C Debug -j8 all
```

必须 **0 warning / 0 error**。当前镜像：

```
text    data     bss
124128   128   67000
```

`navigation/` 已进构建（Debug/Release 各两条 source entry + 两条 include path，测试子目录用
`excluding="tests"` 排除——它们各有一个 `main`）。已用 CubeIDE headless build 验证：
`sources.mk` 只含两个模块目录，镜像同样是 124 128 B。

---

## 7. 跑起来

### 7.1 先看板子

```cmd
tools\banner.cmd            :: SWD 复位 + 打印开机信息（不烧录）
tools\flash_and_monitor.cmd :: 烧录 + 校验 + 抓 15 s
tools\serial_console.cmd    :: 实时 1 Hz 终端，按键 s/g/f/b/l/r/x/c/e/i/d/k/m/h
```

开机横幅里有三行是**必须核对**的：

```
[drive] frame: REVERSED (drives wheels-first)      ← 摆车方向
[ui] cfg CROSS3 3x3 700mm start 2,3 exit 2,1 heading 0 (preset)   ← 参数来源
Block4.5 Part2 ready imu=0 oled=0 i2c=0 bt=0 log=0                ← 各驱动状态
```

`(preset)` = 用编译期预设；`(flash)` = 用面板存过的参数。

### 7.2 让车走

```cmd
:: 一个窗口搞定（全程占住 COM10）
demo\demo_ui.cmd

:: 每趟双击一条（G 路线写死）
demo\demo_1_straight.cmd      :: 清零 → G 0 1400
demo\demo_2_left.cmd          :: 清零 → G -700 700
demo\demo_3_right.cmd         :: 清零 → G 700 700

:: 迷宫模式（路线由 flood_nav 规划，运动由 lidar_guard 放行）
demo\demo_4_maze_north.cmd    :: 清零 → M 2 1
demo\demo_5_maze_west.cmd     :: 清零 → M 1 2

:: 面板：OK 短按=开始、SEL 短按=急停、长按 OK=配置页
```

命令行等价物：

```cmd
tools\bt_run.cmd "0 1400"      :: 清零 + 走（负坐标要带引号）
tools\maze_run.cmd "2 1"       :: 清零 + 迷宫模式去格子 (2,1)
tools\bt_send.cmd "M 3 2"      :: 单条命令（不先 Z 就接着当前位姿跑）
tools\bt_link_check.cmd        :: 证明链路通（打印字节率，0 B/s = 死了）
```

坐标约定：**+y = 前进方向（当前是驱动轮那一端），+x = 前进方向的右侧**，单位 mm，范围 ±5000。
每条 `G`/`M` 前都会先发 `Z`（位姿 + 路径清零），所以发命令前车必须站在起点、且**驱动轮那端**朝北。
`M` 的坐标是**格子号**（`M <列> <行>`，1 起），不是毫米。

### 7.3 三个常见现象

| COM8 上看到 | 含义 | 处理 |
|---|---|---|
| `[maze] no LiDAR verdict after 1000 ms` + `guard veto: result 3` | 雷达没转/数据过期 | 等 1 s 再发命令 |
| `guard veto: result 2` | 覆盖不足（某些方向没证据），看 `CNT:` 里 `mz(... nr...)` | 清场或查雷达 |
| `guard veto: result 1` | 包络内有障碍（120 mm/s 时约 275 mm + 150 mm 车体余量） | 清场；不要为了走而改防撞参数 |

---

## 8. 看懂 1 Hz 状态块

```
[1s] L: blk24 q0/8 p2435 | M: per10.00 jit42 wc11 | C: q0/4 | G: 0/0
[1s] P: eh90.0 ex0 ey0 | QP: 0 | PATH: g0 r0 | MZ: - 2,1 l0
[1s] I2C: ok2516 err0 hold2.4ms | H: 17104/32768 | WD: 0 | IMU: 100/s
[1s] STK: 680 504 464 1280 768 576 636 1096
[1s] T10: m10.00/42/11 p11.38/1383/12 | ov m0 p0
[1s] T50: b51.26/1266/1116 o51.11/1114/17374 | ov b0 o0
[1s] CNT: ql0 qc0 qpt0 imu0 bt(s0 r0 o0 u0) log0 iw0 mz(b0 s0 o0 nr0)
```

| 行 | 含义 |
|---|---|
| 1 | 激光块率 / `Q_Lidar` 峰值 / 最坏解析时间；电机周期、抖动、WCET；`Q_Cmd` 深度；**防撞判定耗时与结论**（0=ALLOW） |
| 2 | 位姿 `eh`(×0.1°)/`ex`/`ey`；`Q_Path` 深度；累计路点数；**迷宫状态字母**、目标格、已规划腿数 |
| 3 | I2C 成功/失败/最长持锁；堆；看门狗（未启用）；实测 IMU 速率 |
| 4 | 8 个任务的空闲栈（顺序固定） |
| 5–6 | 4 个周期任务的 周期/抖动/WCET 与超时计数 |
| 7 | 失败计数器 —— **全 0 才健康**；`mz(...)` 是迷宫的 被拦/否决/观测/无回波束 |

读法：先看 `q`（解析跟上了吗）→ `M: wc`（周期预算）→ `I2C: hold`（是否超 3 ms）→
`STK`（栈够不够）→ `CNT`（有没有静默失败）。

---

## 9. 到成品还差什么（路线图）

完整拆解（工作包、验收标准、内存/实时预算、风险与降级）在
[`Docs/AMR_Project_Plan_CN.md`](Docs/AMR_Project_Plan_CN.md)。摘要：

| 工作包 | 内容 | 估算 | 风险 |
|---|---|---|---|
| WP0 | 标定：轮径/轮距实测、陀螺零漂、雷达零角、**刹车距离→替换防撞初值**、提速到 200–250 mm/s | 4–5 人日 | 中 |
| WP1 | **OGM**：5 cm 建图 + 10 cm 规划栅格，射线投射 + 对数几率 | 5–6 | 低 |
| WP2 | **ICP 扫描匹配**（相关性粗搜 + 点-栅格细化，单精度，5–10 Hz） | 8–12 | **高** |
| WP3 | **A\* on 规划栅格**（膨胀 + 平滑），保留 `flood_nav` 作对比 | 3–4 | 低 |
| WP4 | **双程任务**：Start→Exit→Start，地图跨趟保留，死胡同记忆 | 5–6 | 中 |
| WP5 | DWA-lite 局部避障（复用防撞包络作可行性判据） | 4–5 | 中低 |
| WP6 | 面板补完：电位器、地图只读可视化、按键顺序现场确认 | 2–3 | 低 |
| WP7 | 安全件：IWDG（健康门控）、堵转、电池、物理急停，防撞全模式启用 | 3 | 低 |
| WP8 | 搭 5×5 迷宫、双程联调、计时（目标 45–70 s，30 s 满分作冲刺） | 5–6 | 中 |
| WP9 | 交付物：20 页文档、10 min 视频、计时视频、ZIP、周志 | 8–10 | 中 |

**关键路径是 ICP**：W2 就要跑通原型，跑不通立刻降级（仅航向修正 / 地标重定位），
不要拖到 W6——降级方案与触发条件写在方案的风险表里。

---

## 10. 已知限制

刻意列出来，免得哪一条被读成"比实际更好"。

| 项 | 状态 |
|---|---|
| **认知层（ICP/OGM/A\*/DWA/双程）** | **未开始**。这是 Operate 40 分的主体 |
| **实车迷宫** | **0 趟**。规划、观测、防撞只在主机上验证过 |
| **基准成绩** | 无。5×5 场地还没搭 |
| **雷达零角** | 假定"第 0 束 = 车头正前"，**未标定**。左右反了就把 `MAZE_LIDAR_CW` 取反 |
| **无回波 = 2 m 空闲** | **假定**，不是测量。黑色/斜面/低矮障碍可能打不回来 |
| **场地是胶带（Part 2）** | 2D 雷达看不见地上的胶带；项目场地是泡沫板墙，届时"墙"才真正存在 |
| **按键接线** | 假定是四个独立开关（另一端接 GND）；用 `k` 探测模式现场确认 |
| **配置存储** | 主机测过 48 项，**实车未验**；重启横幅出现 `(flash)` 才算数 |
| **防撞耗时** | 上板未测；`G:` 字段就是给它留的，超 2 ms 就把判定降到每 N 块一次 |
| **轮距/轮径** | `130 mm` / `65 mm` 是**假定值**，从未用卡尺量过——它是转向误差的主导项 |
| **IWDG / 堵转 / 电池监测** | 未实现（`WD: 0` 是刻意的） |
| **蓝牙下行应答** | `G`/`S`/`M` 没有应答；链路是"命令下行、遥测上行" |
| **航向来源** | 陀螺零位取自上电瞬间，上电后车要静止 1–2 s |
| **驱动芯片型号** | `board_pins.h` 只写了 H 桥引脚，需确认是否 AT8236 |

两个物理事实，先说在前面：

- **死区随负载变大**：空载 20–30 % 占空比不转；弱电池下 40 % 也推不动车。导航是闭环所以不受影响，
  但开环点动键在这种情况下不可用。
- **原地转的平移没有被建模**：位姿假设车绕轮轴中心纯旋转、不平移；摩擦和未标定的轮距会让车体
  平移几十毫米——这正是卷尺在转向趟上量到的那部分残差。

---

## 11. 仓库结构

```
Core/Src/app_rtos.c        8 线程、3 队列、4 事件位、1 Hz 块、迷宫跑、UI 页面调度
Core/Src/app.c             启动顺序、NVIC 优先级表、HAL 分发、配置装载
Core/Src/maze.c            适配层：位姿↔格网、45 mm 补偿、格边观测、防撞喂数据（无 HAL）
Core/Src/menu.c            配置页状态机 + 8×21 文本（无 HAL）
Core/Src/ui_config.c       地图参数：预设/校验/CRC（无 HAL）
Core/Src/ui_config_store.c 唯一写 flash 的文件（扇区 7 追加日志）
Core/Src/buttons.c         四键轮询/去抖/长按/事件队列 + `k` 探测
Core/Src/path.c            轴对齐路点 + 航向控制律
Core/Src/motor.c           TIM4/TIM2 PWM + 双轮 PID + 驱动坐标系映射
Core/Src/encoder.c         TIM1/TIM8 硬件 QEP（3 µs 输入滤波）
Core/Src/pose.c            里程计 + 陀螺航向
Core/Src/imu.c             MPU-6500 采样（任务上下文）
Core/Src/i2c_bus.c         I2C1 唯一所有者（优先级继承互斥量）
Core/Src/oled.c            SSD1306 驱动，16 字节分块
Core/Src/lidar.c           RPLidar C1 解析 + 360 格图 + 每束时间戳
Core/Src/telemetry.c       UART5 二进制帧，DMA1_Stream7
Core/Inc/board_pins.h      引脚/定时器/DMA/NVIC/按键 的唯一真源
navigation/flood_nav/      格图寻路组件（纯 C11，55 895 项自测）
navigation/lidar_guard/    防撞判定组件（纯 C11，3 682 项自测）
tools/                     banner / drive_ui / bt_run / maze_run / bench_p0 / nav_run / 主机测试
demo/                      双击快捷方式
Docs/                      设计报告、演示材料、编码规范、交接、**项目方案**
pc_app/                    PC 点云窗口（Python + matplotlib，只做可视化）
```

## 12. 文档

| 文档 | 内容 |
|---|---|
| [`Docs/AMR_Project_Plan_CN.md`](Docs/AMR_Project_Plan_CN.md) | **项目方案**：要求拆解、工作包、排期、风险、验证计划、交付物大纲 |
| [`navigation/flood_nav/README.md`](navigation/flood_nav/README.md) | 洪水漫灌：接口、坐标约定、前瞻语义、有界执行 |
| [`navigation/lidar_guard/README.md`](navigation/lidar_guard/README.md) | 雷达防撞：包络、刹车距离、360 束状态、返回值 |
| [`Core/Inc/maze.h`](Core/Inc/maze.h) | 适配层契约：坐标变换、45 mm 补偿、观测与门控 |
| [`Core/Inc/ui_config.h`](Core/Inc/ui_config.h) | 地图参数：预设、校验规则、存储格式 |
| [`Docs/Block4.5_Part2_Design_Report_CN.docx`](Docs/Block4.5_Part2_Design_Report_CN.docx) | Part 2 设计报告（架构论证、实测数字、bug 复盘）——Operate 与 Implement 的证据来源 |
| [`Docs/CODING_STANDARDS.md`](Docs/CODING_STANDARDS.md) | 这份代码遵循的规则 |
| [`Docs/HANDOVER.md`](Docs/HANDOVER.md) | 上板记录：故障现场、定位手法 |
| [`Docs/NEXT_SESSION.md`](Docs/NEXT_SESSION.md) | 交接：当前状态、待办 |

## 13. 第三方组件

- FreeRTOS 10.3.1 + ST 的 CMSIS-RTOS v2 封装
- STM32F4 HAL
- `pc_app/`：PC 点云窗口（Python + matplotlib，解析二进制遥测帧）

`navigation/` 下两个模块由队友提供（纯 C11、无外部依赖、自带测试），本仓库**未改动其源码**。
课程示例代码与课件**不在**本仓库内。
