# Coding Day 4：接线、配置与验收

本目录（`Code/STM32_Project`）为精简整合后的 STM32F446RE + FreeRTOS 自主迷宫导航固件工程。

## 共享 I2C1 接线

| 信号 | STM32 | 确认的排针 | 连接 |
|---|---|---|---|
| SCL / D15 同行靠里针 | PB8 | CN10-3 | IMU SCL 和 OLED SCL 并接 |
| SDA / D14 同行靠里针 | PB9 | CN10-5 | IMU SDA 和 OLED SDA 并接 |
| GND | GND | 板上 GND | IMU、OLED 与 NUCLEO 共地 |

默认总线为 I2C1、100 kHz（7 位地址，MPU-6500 自动探测 `0x68`/`0x69`、`WHO_AM_I=0x70`）。采用与 STM32 兼容的 3.3 V 信号电平，按模块规格供电。上下排针只要连接同一 PB8/PB9 网络，就共用这条总线；没有另建软件 I2C。

当前默认按带内部电荷泵的 **SSD1306、128×64、7 位地址 0x3C** 编译（见 `week4/Inc/w4_oled.h`）。支持通过编译宏覆盖为 128×32、0x3D 或禁用 OLED（`W4_OLED_CONTROLLER=0`）；SH1106 需要不同驱动。

## 构建与测试

在 `Code/STM32_Project` 目录执行：

```powershell
python -B tools/build.py
python -B tests/run_cortex_tests.py
```

PC 端单元测试在 `Code/PC_Applications` 目录执行 `python -B tools/test_python.py`。

- `../PC_Applications/tools/test_python.py`：运行 39 项 PC 协议、前端状态机与构建脚本单元测试（仅依赖 Python 标准库）。
- `tests/run_cortex_tests.py`：使用 ARM GCC 编译生产 C 源码（配合 HAL/RTOS 测试替身）并在 Unicorn Cortex-M4 仿真器上运行 11 组软件回归（含 IMU/偏置/恢复、偏航校准、OLED/I2C 共享、Noetic A* 规划器、K1/K2 按键消抖与状态机及 25 阶段迷宫闭环仿真）。软件仿真不模拟 FreeRTOS 抢占与物理电气时序，仍需上板实测验证。
- `tools/build.py`：默认使用 `-DUSE_HAL_DRIVER -DSTM32F446xx -DW4_ENABLE_RTOS -DW4_MAZE -DW4_CALIBRATED -DW4_LIDAR_RANGE_OFFSET_M=0.258f` 编译全部固件源码，输出至 `build/maze/Week4_Integrated.elf`、`.hex`、`.bin`（日志在 `build/maze/build.log`）。如自动找不到编译器，可通过 `ARM_GCC` 环境变量或 `--gcc` 指定 `arm-none-eabi-gcc`。工具链来源为 Arm GNU Toolchain。

如需覆盖屏幕尺寸、地址或自定义输出子目录，可执行：

```powershell
python -B tools/build.py --define W4_OLED_HEIGHT=32 --define W4_OLED_ADDR7=0x3d --out build/custom
```

STM32CubeIDE 也可直接导入本目录工程（`.project`/`.cproject`）；若在 CubeIDE 内编译，需同步配置上述预处理宏。

## 运动标定

双轮版使用轮径 68 mm、轮距 175 mm（见 `week4/Src/w4_calibration.c`）。按轮上标记复核后的四倍频计数为物理左轮 1559.45 计数/圈、物理右轮 1561.60 计数/圈，默认启用双路硬件正交编码器（TIM3/TIM8）：

- 物理右轮：E1B 接 PA6 / TIM3_CH1，E1A 接 PA7 / TIM3_CH2。
- 物理左轮：E2A 接 PC6 / TIM8_CH1，E2B 接 PC7 / TIM8_CH2。

当前固件固定采用车尾前置底盘映射：原物理右轮映射为逻辑左轮（`cpr_l=1561.60`），原物理左轮映射为逻辑右轮（`cpr_r=1559.45`），驱动 PWM 与编码器符号均在 `w4_calibration.c` 与 `w4_motor.c` 中自动反转对齐。默认生产构建（`tools/build.py`）已定义 `W4_CALIBRATED` 解锁运动；若不定义该宏则保留运动标定锁（OLED 显示 `MOTION LOCKED`）。

速度与 PWM 上限在 `w4_common.c` 中配置为：`max_v=0.40 m/s`、`max_wheel=0.49 m/s`、`max_w=2.6 rad/s`、`pwm_limit=0.75`，直行基础前馈默认逻辑左 `0.3099` / 右 `0.3559`（对应 `0.18 m/s` 实测地面前馈，高速段叠加 `0.85/m/s` 线性斜率前馈与编码器 PI 闭环）。

## 开机与命令

开机时先保持小车静止。IMU 自动探测地址（`0x68`/`0x69`）、读取身份、唤醒并配置量程/滤波/采样率，连续 200 次静止采样完成 Z 轴零偏标定（若检测到较大 XY 偏置会在 OLED 第 4 行提示 `XY BIAS`）。IMU 航向从相对零开始，位姿层叠加一次世界偏置，使初始朝向默认指向 `+Y`（`π/2` rad）。屏幕逐块初始化，任务每 50 ms 运行一次，每次最多刷新一个 16 字节块；有变化时优先更新，无变化时循环重写现有块以持续验证 `Mtx_I2C1` 的真实共享访问。

每条命令以 `\n` 结尾，可由 PC 界面发送：

```text
START,0,1,N
ROUND,1.75,2.45
MAZE,1.75,2.45
RETURN
SPEED,0.25
GOTO,0,1.4
GOTO,0.7,0.7
CAL?
STOP
RESET
```

- `START,gx,gy[,N|E|S|W|90|0|-90|180|270]`：在停车且 IMU 已就绪时，将当前起点设为标准 5×5 迷宫格 `(gx, gy)` 中心（每格 `0.7 m`，中心 `((g+0.5)*0.7) m`）及指定朝向，清空旧地图并启用规划层隐式迷宫外边界与静态迷宫永久墙体记忆。
- `MAZE,x,y` / `ROUND,x,y`：以当前世界坐标（每轴 `[-5, +5] m`）为目标启动迷宫自主规划与跟踪；`ROUND` 到达终点停稳（400 ms）后自动触发返航至起点 `HOME`。
- `RETURN`：返回本次 `START`/`RESET` 记录的初始起点位置；可在 `MAZE`/`ROUND` 运行期间直接抢占切入返航。
- `SPEED,v`：在线设置巡航速度上限（`0.08–0.40 m/s`，内部按 `0.45 m/s²` 平滑过渡；迷宫模式默认 `0.18 m/s`）。
- `CAL?` / `CAL,l,r` / `CAL,OFF`：查询、设置或关闭直行基础占空比前馈标定（修改需处于静止状态）。
- `GOTO,0,d`（`d ∈ [0, 5] m`）：沿 `RESET`/`START` 保存的朝向定长直行，车头误差超过 3° 时先原地对齐，停稳后开始累计行程。
- `GOTO,x,y`（每轴 `[-5, +5] m`）：两段正交坐标路线（若 X/Y 均需移动则先沿 Y 再沿 X，路径点间距 5 cm）。
- `RESET`：停车且 IMU 有效时将位姿复位到 `(0, 0, +Y)` 并清空地图与轨迹（不启用 5×5 外边界）。
- `STOP`：独立锁存停车标志，即使命令队列满也能立即请求停车并清空路径/命令队列。

## 实际 mutex 与调度证据

IMU 的身份探测、寄存器写入、采样和 OLED 分块写入（包括静止画面的周期重写）均通过 `w4_i2c_bus.c` 的同一个 `Mtx_I2C1`，使用 `osMutexPrioInherit`。异步 I2C 在完成、总线空闲或确认硬件复位后才归还调用方缓冲区并释放 mutex。IMU 超时会使样本无效，连续错误触发总线恢复与重新初始化。

PC 程序说明见 `PC_Applications/README_PC.md`。默认每 50 ms 发送 IMU (`I`) 与导航 (`N`) 数据，每秒发送一次系统诊断：

- `B`：IMU/OLED 各自获取锁次数、IMU 最大等待 tick、OLED 最大持锁 tick、完成次数、传输超时、恢复次数；tick = 1 ms。两种 acquisition 持续增加证明两个设备真实共享访问。
- `S`：定时器触发、采样完成、采样失败、信号量合并、IMU 校准标志、OLED 状态（0 未配置、1 初始化、2 就绪、3 IO 错误）。以两个时间点的完成数差 / 时间差计算实际采样率。
- `T`：每秒轮换上报一个任务，含任务 ID、名称、优先级、配置栈字节、唤醒次数、最大实际周期/耗时/抖动（微秒）、截止时间错失、最小空闲栈。
- `Q`：毫秒、LiDAR 队列当前深度/容量、命令队列深度/容量、路径队列深度/容量、命令队列满次数、路径回压次数。LiDAR 额外序号/覆盖统计见 `LidarDma_GetStats()`。

7 个 FreeRTOS 任务配置（见 `week4/Src/w4_rtos.c`）：

| 任务 | 优先级 | 栈大小 | 调度方式 |
|---|---|---|---|
| `W4Control` | `osPriorityHigh` | 2048 B | 10 ms 周期（编码器/位姿/控制/电机） |
| `W4Imu` | `osPriorityAboveNormal2` | 1536 B | 10 ms（TIM5 100 Hz 触发二值信号量 `Sem_ImuTick`） |
| `W4BleRx` | `osPriorityAboveNormal1` | 1536 B | 事件驱动（USART3 RX 中断通知） |
| `W4Lidar` | `osPriorityAboveNormal` | 2048 B | 事件驱动（`Q_Lidar` DMA 半块就绪） |
| `W4BleTx` | `osPriorityNormal1` | 2048 B | 50 ms 周期发布与 ADC 电位器轮询 + 20 ms 按键轮询 + USART3 TX DMA 事件驱动 |
| `W4Path` | `osPriorityNormal` | 2048 B | 队列/周期轮询（路径生成与迷宫 SLAM/A* 规划） |
| `W4Oled` | `osPriorityLow` | 1536 B | 50 ms 周期分块刷新 |

队列容量：`Q_Lidar=8`、`Q_Cmd=8`、`Q_Path=64`。耗时统计通过 DWT 周期计数器包围实际处理段，排除下一次事件等待；包含被高优先级任务抢占的墙钟时间。

## 上板验收清单

1. 同时连接真实 IMU/OLED；确认 OLED 状态为 `2`、`B` 帧两设备获取锁计数持续增长；缺失设备须能看到失败而不是伪造成功。
2. 分别记录 IMU 单独运行和 OLED 内容持续变化时至少 30 s 数据，比较实际采样率、最长间隔、等待/持锁时间和合并触发数。必要时用逻辑分析仪解码 PB8/PB9 的 MPU 地址及 OLED 地址，证明没有交错事务。
3. 展示 7 个任务的优先级、配置栈与实测栈余量、10/50 ms 周期与事件唤醒；展示三个队列的数据结构、容量（8/8/64）和溢出/回压策略。
4. 完成目标导航及迷宫往返试验，用实际测量记录终点 X/Y 误差和航向误差，同时保留 PC 遥测日志；不能只把内部里程计当成真实位置。
5. 运动中测试 `STOP`、传感器失效保护、复位后再次导航以及碰墙/近障脱困恢复。
6. 静止状态测试 PA0 电位器调速与 PC4/PC5 按键（K1 启动往返、K2 立即返航 + 100 ms 消抖），确认开机未发 `START`/`RESET` 时按 K1 无反应，且小车行进期间电位器与按键均锁定忽略。

Cortex-M4 软件仿真和 ARM 编译仅证明软件逻辑回归与链接；OLED 型号、接线、电气时序、物理路径和终点精度均需实物验证。

## 迷宫固件

在本目录执行 `python -B tools/build.py`（`--maze` 参数保留兼容，默认即迷宫生产构建），生成 `build/maze/Week4_Integrated.{elf,hex,bin}`。PC 端操作说明见 `PC_Applications/README_PC.md`。

| 模块或逻辑轮 | 实车连接 |
|---|---|
| MPU-6500 与 OLED | I2C1 PB8/PB9，CN10-3/5（100 kHz） |
| HC-04 蓝牙 RX/TX | STM32 USART3 TX/RX，PC10/PC11，CN7-1/2（921600 bps，TX DMA1 Stream3） |
| RPLIDAR C1 RX/TX | STM32 USART1 TX/RX，PA9/PA10，CN10-21/33（460800 bps，RX 循环 DMA2 Stream2，250 B / 10 ms 半块） |
| 逻辑左（原物理右） | PB6/PB7 TIM4 CH1/2，编码器 PA6/PA7 TIM3，1561.60 计数/圈 |
| 逻辑右（原物理左） | PB14/PB15 TIM12 CH1/2，编码器 PC6/PC7 TIM8，1559.45 计数/圈 |
| 电位器调速（ADC1） | PA0，CN8-1 / A0（ADC1_IN0，3.3 V & GND），静止单次轮询调速（`0.08–0.40 m/s`，可用 `--define W4_ENABLE_ADC_UI=0` 关闭） |
| 按键 K1（启动往返） | PC4，CN10-34（紧邻 CN10-33 / PA10），接 GND 低电平有效，内部上拉 + 100 ms 软件消抖 |
| 按键 K2（立即返航） | PC5，CN10-6（紧邻 CN10-5 / PB9），接 GND 低电平有效，内部上拉 + 100 ms 软件消抖 |

本地人机交互行为（见 `week4/Inc/w4_adc_ui.h`、`week4/Src/w4_adc_ui.c`、`week4/Inc/w4_button_ui.h`、`week4/Src/w4_button_ui.c`，默认启用，可分别用 `--define W4_ENABLE_ADC_UI=0`、`--define W4_ENABLE_BUTTON_UI=0` 关闭）：
- **PA0 电位器调速**：仅在静止/到达状态下以 20 Hz 单次软件轮询采样（无 DMA/中断），启动及停车后先做 200 ms 预热锚定，超过死区才更新巡航上限（`0.08–0.40 m/s`）并回报 `SPEED_MMPS_*` ACK；蓝牙下发 `SPEED,v` 后自动重锚定不互抢，运行期间完全锁定。若未接电位器，建议编译时关闭 `W4_ENABLE_ADC_UI=0` 或将 PA0 接地，避免模拟悬空噪声。
- **K1/K2 实体按键**：仅在静止或到达状态生效（`PLANNING`/`TRACKING`/停车或复位过程中忽略），采用 20 ms 轮询 + 100 ms 对称软件消抖与单次边沿触发。
- 开机后须先通过蓝牙发送 `START` 或 `RESET` 设定起点与地图，否则按 K1 无反应、小车不启动；就绪后按 K1 触发 `ROUND` 往返，优先复用蓝牙最近一次 `ROUND`/`MAZE` 目标，未设置时使用默认出口 `(1.75, 2.45)` m（5×5 格 `(2,3)`，支持 `W4_BTN_DEFAULT_GOAL_X_M`/`W4_BTN_DEFAULT_GOAL_Y_M` 宏覆盖）。
- 静止/到达状态且已设起点或已到达终点后按 K2 触发 `RETURN` 返航至当前 `HOME`。

当前迷宫导航核心配置（见 `planner_config.h`、`w4_maze.c`、`w4_noetic_motion.c`、`w4_control.c`）：

- **地图与 SLAM**：5 cm 网格（`213×213`，覆盖 `±5.3 m`，4 bit/格打包共用规划地图）；1.5°（240 射线）按 10 ms 雷达半块做位姿外推去畸变；默认径向测距偏置补偿 `W4_LIDAR_RANGE_OFFSET_M=0.258f`；采用正则化 3-DOF 点到线 ICP 联合修正 `(x, y, θ)` 漂移；在 `START` 启用的静态迷宫模式下，已确认墙体再次命中后晋升为永久记忆墙（不再被擦除），同时启用隐式规划外边界 `[-0.25, 3.75]×[-0.25, 3.75] m`（围绕标准 `[0, 3.5]×[0, 3.5] m` 5×5 迷宫预留 `±0.25 m` 起始摆放偏角容差）。
- **规划与控制**：物理半径 `0.15 m`、硬净空 `0.175 m`、三层软膨胀代价（`0.20 / 0.25 / 0.30 m`）；A* 寻路 + 历史路径亲和力 + 二次平滑与安全圆角；无路或目标被占时在 `0.35 m` 半径内自动执行终点安全吸附并后台持续重规划；支持 `RETURN` 面包屑兜底回退、双通道碰墙/卡轮检测（编码器堵转 + 速度自适应近障保护）与斜退脱困印墙重规划；迷宫默认巡航 `0.18 m/s`，可通过 `SPEED` 调至 `0.08–0.40 m/s`，过弯自动按曲率与速度自适应降速和调整角速度。
- **雷达安装偏置**：C1 零度朝车头、俯视顺时针角度递增（默认 `W4_C1_ANGLE_SIGN=-1`）；若安装位置相对双轮轴心存在前向/左向偏移，可通过 `--define W4_C1_FORWARD_OFFSET_M=...` 和 `--define W4_C1_LEFT_OFFSET_M=...` 覆盖（默认均为 `0.0f`）。
