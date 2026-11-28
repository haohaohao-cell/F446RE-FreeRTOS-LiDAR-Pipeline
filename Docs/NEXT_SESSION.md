# 交接文档 —— 上板验证与后续开发（2026-11-28）

> **用途**：把当前状态交给一个零上下文的新对话。把 §0 整段粘过去即可开始。
> 上一版交接（11-19 / 11-26，Part 2 阶段）已被本文件取代；历史细节仍在
> `Docs/HANDOVER.md`、`Docs/Block4.5_Part2_Design_Report_CN.docx` 里。
>
> **一句话状态**：代码已合入并推送到 GitHub（`part2` = `main` = `eef2e45`），
> 构建 0 warning、7 组主机测试全过；**下一步是第一次上板**，然后按
> `Docs/AMR_Project_Plan_CN.md` 推进认知层（OGM / ICP / A\* / DWA / 双程）。

---

## 0. 给新对话的开场白（整段复制）

```
继续 EBU6470U 团队项目：全嵌入式 2D-LiDAR AMR（NUCLEO-F446RE）。
最终目标写在 README.md 顶部；逐条完成度在 README.md §2；完整方案在
Docs/AMR_Project_Plan_CN.md；本文件是交接。

工程：D:\嵌入式小车\CodingDay_F446RE，分支 part2，HEAD = eef2e45
（= origin/main = origin/part2，工作区干净）。
先读三份再动手：
  README.md                         —— 项目总览 + 逐条完成度 + 1 Hz 字段 + 已知限制
  Docs/AMR_Project_Plan_CN.md       —— 工作包/排期/风险/验收标准
  Docs/NEXT_SESSION.md              —— 本文件（上板清单 + 坑 + 命令速查）

当前状态：
- 平台层已完成并实测：8 线程/3 队列/4 事件位、10 ms 控制环（11 µs WCET）、
  雷达 24–25 块/s、I2C 持锁 2.4 ms、蓝牙 7.5 kB/s、优先级继承 11→13。
- 项目相关层只完成了"格图规划 + 雷达防撞 + 车载参数配置"：
  flood_nav/lidar_guard 两个纯 C11 组件（协作者提供，一行未改）已进构建，
  由 Core/Src/maze.c 适配；OLED + 四键可改地图参数并存 flash。
- 认知层（OGM / ICP / A* / DWA / 双程任务）尚未开始。

接下来要做的，按顺序：
1) 第一次上板：烧录 + 跑 §2 的验证清单（这是本轮的唯一目标）。
2) 标定：轮径/轮距实测、陀螺零漂、雷达零角、刹车距离（替换防撞初值）、
   提速到 200–250 mm/s（WP0）。
3) 让"未知地图"能跑：§6.1 的三处补丁（约 130 行 + 测试）。
4) 认知层：OGM → ICP → A* → 双程 → DWA（§6.2，按方案的 WP1–WP5）。

硬约束（不得违反）：
- 编译必须 0 warning / 0 error：make -C Debug -j8 all
  （基线 text 124128 / data 128 / bss 67000）
- 主机测试必须全过：tools\host_tests\run_tests.cmd
  （65/196/18/57/48/55895/3682）
- 不许改 navigation/ 下两个组件的源码（它们各有 55895 / 3682 项自测）
- 不许用改编译选项的方式压警告
- 没有实测数据的，一律写「待实测」，不许编造数字
- 保持 8 线程架构；不碰 PA13/PA14（SWD）、不换右电机动力线
- PC 侧只做离线可视化，不参与控制环（brief 明令）

上板前请先看 §2 和 §3：本轮有 6 项"只在 PC 上验证过"的东西，
第一次上板时它们最可能是问题来源，不要误判成固件坏了。
```

---

## 1. 现在是什么状态

| 项 | 值 |
|---|---|
| 工程 | `D:\嵌入式小车\CodingDay_F446RE` |
| 分支 / 提交 | `part2` = `main` = `eef2e45`（已推送；工作区干净） |
| 构建 | `make -C Debug -j8 all` → **0 warning / 0 error**，`text 124128 / data 128 / bss 67000` |
| 主机测试 | 7 组全过：协议 65 / 路径 196 / 里程计 18 / 适配层 57 / 配置界面 48 / flood_nav 55 895 / lidar_guard 3 682 |
| 构建产物 | `Debug\CodingDay_F446RE.elf`（11-26 22:14 构建） |
| 与 Part 2 的关系 | Part 2 的验收线（`G` 三趟）**原样保留**；`M` 与面板是新增通道，不影响 `G` |

### 1.1 本轮新增（11-26，都已提交）

| 提交 | 内容 |
|---|---|
| `4e9a589` | flood_nav / lidar_guard 接进固件：`maze.c` 适配层、`M` 命令、控制器里的防撞门、雷达每束时间戳 |
| `b53b2ee` | `navigation/` 进 `.cproject`（测试目录 `excluding="tests"`）、`maze_run.cmd` |
| `94ec7ad` / `c90e5f3` | 项目方案文档（要求对照、WP0–WP9、风险、交付物） |
| `9963b39` | 地图参数配置界面：`buttons.c` / `menu.c` / `ui_config.c` / `ui_config_store.c` |
| `0adc344` | 车在跑时不允许停在配置页（配置页里 SEL 是"下一字段"，不能兼职急停） |
| `eef2e45` | README 中英双份重写（面向 brief 的成品） |

### 1.2 六项"只在 PC 上验证过"（第一次上板重点看）

1. 防撞判定的 MCU 耗时（`G:` 字段，上板第一次有数）。
2. 四个按键的**接线形式**（独立开关 vs 电阻梯形）——用 `k` 探测模式确认。
3. 按键的**物理顺序**（丝印不等于功能顺序）——同上。
4. 配置存储的 flash 写入（扇区 7 追加日志）。
5. 迷宫模式的实车行为（**0 趟**）。
6. 雷达零角（假定第 0 束 = 车头正前）。

---

## 2. 第一次上板：按这个顺序做

### Step 0 —— 摆车与接线（5 分钟，先做，省一半排查）

- 车必须**驱动轮那一端**朝向你要跑的方向（固件是 `BOARD_DRIVE_FRAME_REVERSED 1`）。
  摆反了不会报错，闭环会一路修正到错的方向。
- 雷达在转；蓝牙已配对成 COM10；USB 已接（COM8）。
- 四个按键的线已接到 **PB1 / PB13 / PB14 / PB15**，且按键另一端**接 GND**。
- 电池电量足够（弱电池下 40 % 占空比也推不动车）。

### Step 1 —— 烧录 + 读横幅

```cmd
tools\flash_and_monitor.cmd      :: 烧录 + 校验 + 抓 15 s
tools\banner.cmd                 :: 只复位 + 打印，不烧录
```

**必须逐行核对**（`tools\banner.cmd` 会直接给判读）：

```
[drive] frame: REVERSED (drives wheels-first)                      ← 摆车方向对了吗
[ui] cfg CROSS3 3x3 700mm start 2,3 exit 2,1 heading 0 (preset)    ← (preset) 还是 (flash)
Block4.5 Part2 ready imu=0 oled=0 i2c=0 bt=0 log=0                ← 五个都是 0 才对
```

| 现象 | 含义 | 处理 |
|---|---|---|
| `imu=-1` | IMU 初始化没成功（冷启动常见） | 静置 2 s 再复位一次；连续两次失败才查线 |
| `oled=-3` | 面板没应答 | 查 I2C 线 / 地址 0x3C |
| `bt=-1` | UART5 没起来 | 查蓝牙模块供电 |
| 第一行不是 `REVERSED` | 驱动坐标系不对 | 别开车，先改 `board_pins.h` |

### Step 2 —— 台架（轮子架空）

```cmd
tools\serial_console.cmd
```

| 按键 | 期望 | 不合格时 |
|---|---|---|
| `h` | 打印完整按键帮助 | — |
| `f` / `b` | 两轮同向快转 1.5 s 后自停 | 单轮不转 → 查该通道 PWM/接线 |
| `l` / `r` | 只有一侧转 | 转的是另一侧 → `board_pins.h` 的左右映射 |
| `x` | 立刻停 | — |
| `e` | 打印编码器计数与 rpm | rpm 恒 0 → QEP 没配 |

### Step 3 —— 地面回归（`G` 三趟）

```cmd
demo\demo_1_straight.cmd     :: 清零 → G 0 1400
demo\demo_2_left.cmd         :: 清零 → G -700 700
demo\demo_3_right.cmd        :: 清零 → G 700 700
```

判据：13 s 左右、两条腿都走完、转向方向正确、自己停（`QP: 0`）。
**这一步是回归**：它走的还是 Part 2 的代码路径，如果这一步不对，先别碰迷宫模式。

### Step 4 —— 面板四键（新功能，第一次验）

```cmd
tools\serial_console.cmd
:: 敲 k，进入探测模式
```

```
[btn] probe ON
[btn] press each key; the line shows raw PREV NEXT SEL OK
[btn] raw 1111  pressed: none | stable 1111          ← 没按键时
[btn] raw 0111  pressed: PREV | stable 0111          ← 按下第一个键时
```

- 逐个按，记下**哪个位置变成 0**，这就是物理键 → 逻辑键的映射；
  若与 `board_pins.h` 里 `BOARD_KEY_*` 的顺序不符，改那四对宏（两行）。
- **四个都不动** → 不是独立开关（单线梯形或没引出）：只需改 `buttons.c` 一个文件，
  菜单/配置层不动（它们无 HAL）。
- 探测完再敲一次 `k` 关掉。

面板功能验证：

| 动作 | 期望 |
|---|---|
| 状态页显示 | `NAV v0.5 MZ- >CFG` / `MAP 3x3 700mm` / `OK=GO SEL=STOP` |
| 短按 `OK` | COM8 出现 `[ui] run queued: ...`，车按存好的参数跑 |
| 短按 `SEL` | `[ui] STOP from the panel`，车立刻停 |
| 长按 `OK` 600 ms | 进配置页（8 行文字）；`‹›` 改值、`SEL` 切字段、`OK` 保存并开始、长按 `OK` 取消 |

### Step 5 —— 配置存储（第一次验 flash）

1. 长按 `OK` 进配置页 → `SEL` 切到 `PRESET` → `›` 切到 `MAZE5`（变成 5×5 / 700 mm）。
2. `OK` 保存 → COM8 应打印 `[ui] saved to flash`，然后**会开始一趟**（注意拦车或先架空）。
3. **断电重启** → 横幅必须变成：
   ```
   [ui] cfg MAZE5 5x5 700mm start 1,5 exit 5,1 heading 0 (flash)
   ```
   `(flash)` 说明存住了；还是 `(preset)` 说明写失败（见 §3 第 6 条）。
4. 验完切回 `CROSS3`（`OK` 一次即可），否则下一次 `M` 会用 5×5 参数。

### Step 6 —— 迷宫模式（`M`，只在 3×3 胶带场上验）

```cmd
demo\demo_4_maze_north.cmd    :: 清零 → M 2 1（北臂）
tools\maze_run.cmd "1 2"      :: 清零 → M 1 2（西臂，与 demo_2 同目标）
```

**预期 COM8 输出**：

```
[maze] run 3x3 cell 700 mm (CROSS3): start 2,3 heading 0 -> goal 2,1
[maze] leg -> 0,655 (7 waypoints)
[maze] leg -> 0,1355 (7 waypoints)
[maze] goal 2,1 reached and stopped
[maze] summary: legs 2 | obs 2 (0 wall) | guard N veto / M checks, wc XXX us | blocked 0
```

**同时记三个数**（这是本轮最想要的实测数据）：

| 数 | 在哪 | 参考 |
|---|---|---|
| 防撞判定最坏耗时 | 1 Hz 第 1 行 `G: <us>/<verdict>` | 目标 < 2 ms；超了就把判定改成每 N 块一次 |
| 观测数 / 无回波束 | `CNT:` 里 `mz(o<nr...>)` | `o` 应随腿数增长；`nr` 很大说明回波弱 |
| 目标格判定 | 1 Hz 第 2 行 `MZ:` | 跑到终点应为 `D` |

### Step 7 —— 把数字抄进 §8

上板结束后把实测值补到 §8 的表里（`G:` 耗时、`MZ:` 结果、失败计数器），
下一轮才有对照。**不要凭印象写，抄日志。**

---

## 3. 上板必踩的坑（按出现频率排序）

| # | 现象 | 根因 | 处理 |
|---|---|---|---|
| 1 | 车朝反方向跑 | 摆车方向与 `REVERSED` 不符 | 驱动轮朝你要去的方向，重发命令 |
| 2 | `[maze] no LiDAR verdict after 1000 ms` + `guard veto: result 3` | 雷达没转/数据过期（`3` = STALE） | 等 1 s 重发；确认雷达在转、COM8 有 `blk` |
| 3 | `guard veto: result 2` | 覆盖不足：某些方向没证据 | 看 `nr`；场地太开阔或雷达脏 |
| 4 | `guard veto: result 1` | 包络内有障碍（120 mm/s 时约 275 mm + 150 mm 车体余量） | 清场；**不要为了走而放宽防撞参数** |
| 5 | 按键完全没反应 | 不是独立开关，或线没接 GND | 先 `k` 探测；若四线都不动，改 `buttons.c` |
| 6 | 保存后重启还是 `(preset)` | flash 写失败（扇区保护/编程错误） | 把 `ui_config.h` 的 `UI_CONFIG_FLASH` 设 0 退化成 RAM；再查 `HAL_FLASH_*` 返回值 |
| 7 | `I2C: err` 每秒增长 | 面板/IMU 的杜邦线松（面板是胶带固定的） | 查 SCL/SDA 两根线，别怀疑固件 |
| 8 | `iw` 每秒 +10，航向显示 `wheel` | IMU 错过初始化窗口（冷启动） | 静置 2 s 再复位 |
| 9 | **5×5 有墙迷宫撞第一堵墙就停** | 观测被 3×3 的门控挡掉（§6.1 ①） | 这是已知限制，不是故障；补丁在 §6.1 |
| 10 | 改了 `.cproject` 后 `make -C Debug` 看不到新文件 | CubeIDE 的 makefile 是生成的 | 用 CubeIDE 构建一次，或跑下面的 headless 命令 |

`Debug/` 被 git 忽略，但**本地**的 makefile 由 CubeIDE 生成。新增源文件后必须重新生成：

```powershell
$ide = "D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\stm32cubeide.exe"
& $ide -nosplash -application org.eclipse.cdt.managedbuilder.core.headlessbuild `
  -data "$env:TEMP\ws_dsh" -import "D:\嵌入式小车\CodingDay_F446RE" `
  -build "CodingDay_F446RE/Debug"
```

---

## 4. 命令速查

```powershell
# 构建（先加工具链到 PATH）
$env:PATH = "D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.make.win32_2.2.100.202601091506\tools\bin;D:\CubeIDE\STM32CubeIDE_2.1.1\STM32CubeIDE\plugins\com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.14.3.rel1.win32_1.0.100.202602081740\tools\bin;" + $env:PATH
make -C Debug -j8 all
```

```cmd
:: 主机测试（不需要硬件）
tools\host_tests\run_tests.cmd

:: 烧录 / 看板 / 控制台
tools\flash_and_monitor.cmd
tools\banner.cmd
tools\serial_console.cmd            :: 控制台按键 s/g/f/b/l/r/x/c/e/i/d/k/m/h

:: 蓝牙（COM10）
tools\bt_run.cmd "0 1400"           :: 清零 + G
tools\maze_run.cmd "2 1"            :: 清零 + M
tools\bt_send.cmd "S"               :: 单条
tools\bt_link_check.cmd             :: 证明链路（看字节率）

:: 双击演示
demo\demo_1_straight.cmd  demo_2_left.cmd  demo_3_right.cmd
demo\demo_4_maze_north.cmd  demo_5_maze_west.cmd  demo_0_stop.cmd
```

控制台按键：`s` 停雷达 · `g` 重启雷达 · `f/b` 两轮正/反 · `l/r` 单侧 · `x` 停 ·
`c` 清零位姿 · `e` 读编码器 · `i` 优先级继承演示 · `d` I2C 扫描 · `k` 按键探测 ·
`m` 迷宫跑 · `h` 帮助。

---

## 5. 代码地图（改哪里）

| 想改什么 | 去哪里 | 说明 |
|---|---|---|
| 引脚/定时器/DMA/NVIC/按键 | `Core/Inc/board_pins.h` | 唯一真源；`BOARD_KEY_*` 四对宏管键位顺序 |
| 任务、队列、事件位、1 Hz、UI 调度 | `Core/Src/app_rtos.c` | `maze_run()`、`ui_*` 都在这里 |
| 位姿↔格网、格边观测、防撞喂数据 | `Core/Src/maze.c` | 无 HAL；改了要跑 `test_maze` |
| 地图参数（预设/校验/存储格式） | `Core/Src/ui_config.c` | 无 HAL；改了要跑 `test_ui` |
| 菜单界面与文本 | `Core/Src/menu.c` | 无 HAL；8 行 × 21 列 |
| 按键读取 | `Core/Src/buttons.c` | 唯一知道"键怎么接"的文件 |
| flash 存储 | `Core/Src/ui_config_store.c` | 唯一写 flash 的文件（扇区 7 追加日志） |
| 路点几何与跟踪律 | `Core/Src/path.c` | `PATH_V_MAX_MM_S` 等参数在这里 |
| 电机 PID / 驱动坐标系 | `Core/Src/motor.c`、`board_pins.h` | |
| 雷达解析 / 360 格图 / 每束时间戳 | `Core/Src/lidar.c` | |
| **格图寻路（不改）** | `navigation/flood_nav/` | 55 895 项自测 |
| **防撞判定（不改）** | `navigation/lidar_guard/` | 3 682 项自测 |

---

## 6. 下一步

### 6.1 P1：让"未知地图"能跑（约 130 行 + 测试，2–3 天）

现在 **"有墙 + 地图未知"这个组合跑不了**：3×3 能跑是因为墙是**预置**的，不是因为它小。
三个断点：

**① 观测门控写死成"十字"** — `Core/Src/maze.c` 的 `maze_observe_scan()`：

```c
if ((maze_in_cross(cell) == 0U) || (maze_in_cross(neighbour) == 0U))
{
    continue;   /* 本意是"别让 5 m 射线把场外确认成通路" */
}
```

5×5 时它把第 2 列/第 2 行以外的墙全丢掉，地图永远学不到东西。
改法：`maze_seed_field()` 把**被它预置过的边**记进位图 `uint32_t s_seeded[32]`（每格 4 bit），
门控改成"只保护位图里的边"，其余边一律允许雷达写入。

**② 没有失败记忆** — `app_rtos.c` 的 `maze_run()` 在 `BLOCKED` / `TIMEOUT` 分支里，
把**最后一条腿的目标方向那条边**记成 WALL（`flood_nav_observe()`），再规划就会绕开。
建议配一个"同一格失败 3 次就永久封"的上限，防止来回震荡。

**③ 每趟清图** — `maze_run()` 一进来就 `maze_begin()` → `flood_nav_init()`。
注意：`flood_nav` 的 goal 是 **init 时固定**的、运行中不能改，所以"保留地图 + 换 goal"
不能靠不清图实现。正确做法：`maze.c` 维护一份**边状态快照**（32×32×4 边 × 2 bit ≈ 1 KB），
`maze_begin()` 之后把快照 **replay** 回 flood_nav；这样既能换 goal，又能 Exit→Start。

验收：5×5 实体迷宫里 Start→Exit 走通（允许撞墙试错），`MZ:` 最终为 `D`；
`run_tests` 加一组"撞墙→记墙→绕路"的用例。

### 6.2 P2：认知层（WP1–WP5，25–33 人日）

按 `Docs/AMR_Project_Plan_CN.md`：**OGM → ICP → A\* → 双程任务 → DWA**。
顺序不能反（ICP 用 OGM 作参考，A\* 用规划栅格，双程依赖地图留存）。
**关键路径是 ICP**：先塞进 LiDAR 任务做原型，实测 WCET > 3 ms 就拆成第 9 线程。

### 6.3 P0.5：标定（WP0，4–5 人日，认知层之前做）

轮径/轮距卡尺实测、陀螺零漂、**雷达零角**、**刹车距离实测 → 替换 `lidar_guard` 里
`brake_mm_s2 = 200` 的初值**、提速到 200–250 mm/s。没有这一步，ICP 和 DWA 都在猜。

### 6.4 其余小活（各半天到两天，可插空）

电位器（PA7/ADC1_IN7）、面板"回原点"（复用 `M <起点格>`）、IWDG（健康门控喂狗）、
堵转检测、电池监测、物理急停、防撞门全模式启用。

---

## 7. 评分与交付物（提醒用）

- 80 % 定性（Conceive 10 / Design 10 / Implement 20 / Operate 40 / Reflection 10 / Teamwork 10）
  + 20 % 基准（5×5 / 70 cm / 两趟 ≤120 s / ≤30 s 满分）。
- 交付物：≤20 页文档、≤10 min 产品视频、无剪辑计时视频、代码 ZIP、每周进度日志。
- **每个声称实现的要求都必须有演示证据**；口头说明或代码展示不算。

---

## 8. 上板记录（本轮填写）

| 日期 | 项目 | 实测 | 结论/处理 |
|---|---|---|---|
| 2026-11-28 | 烧录 + 横幅 | | |
| | `G:` 防撞判定耗时 | | 目标 < 2 ms |
| | 按键探测（`k`） | | 四键映射：PREV=? NEXT=? SEL=? OK=? |
| | 面板起步 / 急停 | | |
| | 配置存 flash（重启 `(flash)`） | | |
| | `M 2 1`（3×3 北臂） | | `MZ:` ? legs ? |
| | `M 1 2`（3×3 西臂） | | 与 `demo_2_left` 对比 |
| | 1 Hz 失败计数器 | | 应全 0 |
| | `hold`（配置页刷新时） | | 预期 ~3 ms |

---

## 9. 本轮结束时的结论（留给下次）

- 代码状态：`eef2e45`，构建与测试全绿，**未上过车**。
- 下一次的第一件事：§2 的 Step 1–3（烧录、台架、`G` 三趟回归）。
- 然后按 §6.3（标定）→ §6.1（未知地图补丁）→ §6.2（认知层）推进。
