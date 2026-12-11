# PC 监控与控制前端（PC_Applications）

PC 前端位于 `Code/PC_Applications`。可直接双击 `launch_frontend.cmd` 选择 BLE / 串口 / Demo 模式启动，或在菜单选择 `[5]` 一键创建 `.venv` 并安装 `requirements.txt` 依赖（`matplotlib`、`pyserial`、`bleak`）。

在 `Code/PC_Applications` 目录运行：

```powershell
.\tools\setup_pc.ps1
.\tools\run.ps1 -Mode Demo
.\tools\run.ps1 -Mode Live -BleAddress C4:25:01:17:00:02
.\tools\run.ps1 -Mode Live -Port COM5
.\tools\run.ps1 -Mode Test
.\tools\run.ps1 -Mode Build
.\tools\run.ps1 -Mode FirmwareTest
```

如需指定 Python 路径，可使用 `.\tools\setup_pc.ps1 -Python '完整Python路径'`。安装、下载、`TEMP`/`TMP`/`TMPDIR`、pip 与 matplotlib 缓存均隔离在 `.runtime` 目录内；`-SkipInstall` 仅准备目录与环境变量，不联网安装。

`tools/prepare_tk.ps1` 从当前 Python 基座复制匹配的 Tcl/Tk 数据到 `.runtime/tcl`，并在当前进程设置 `TCL_LIBRARY`、`TK_LIBRARY`。`run.ps1` 的 Live/Demo 模式与 `setup_pc.ps1` 已自动调用该脚本，不修改系统环境变量。

协议解析、模拟接收和 PC 单元测试仅依赖 Python 标准库；GUI 需要 `matplotlib`、串口需要 `pyserial`、BLE 需要 `bleak`。直接手动运行 `monitor.py` 前，先在同一 PowerShell 中执行 `. .\tools\setup_pc.ps1 -SkipInstall` 以继承缓存和 Tcl/Tk 设置。

连接和控制：

```powershell
python -B monitor.py --list-ports
python -B monitor.py --port COM5 --baud 921600 --log logs/live.bin
python -B monitor.py --ble C4:25:01:17:00:02
python -B monitor.py --port COM5 --headless --duration 10 --command STOP
.\tools\run.ps1 -Mode Live -Port COM5
.\tools\run.ps1 -Mode Demo
```

直接使用 `--log` 时需先确保输出目录存在；`run.ps1` 会自动创建 `logs/` 目录并按时间戳记录原始二进制日志。UART 默认 `921600` bps；BLE 默认 UART 特征 `0000ffe1-0000-1000-8000-00805f9b34fb`，可用 `--ble-char` 覆盖；模块如要求有响应写入，增加 `--ble-response`。BLE 命令按至多 20 字节分段发送。连接或订阅失败的具体异常会保留在状态栏并写入 stderr。串口与 BLE 断开后自动重连；断开时丢弃未发送命令，重连后需重新提交。`--command` 仅在首次连接后发送一次，不在重连后重复。

界面布局与交互：
- **左图**：5 cm 物理网格 SLAM 地图（`imshow` 渲染已确认墙体、已探索自由区与未知区）、起点标记、绿色/橙色虚线规划路径、蓝色去程轨迹、橙色返程轨迹、实时位姿箭头与当前目标；点击左图会自动将对应世界坐标填入命令栏（按 `Auto Return` 开关生成 `ROUND,x,y` 或 `MAZE,x,y`），需按 `Send Cmd` 或回车才会发送。
- **右图**：最近 3 秒激光雷达点云，按当前世界航向旋转到以雷达为原点的世界坐标轴（World X / World Y），同步显示当前车头方向线。
- **控制区**：提供标准 5×5 迷宫快捷控制（`Start` 格坐标默认 `0,1`、`Dir` 航向切换 `N/E/S/W`、`Set Start` 发送 `START,gx,gy,DIR`；`Exit` 格坐标默认 `2,3`、`Auto Return: ON/OFF` 切换、`Run Exit` 发送 `ROUND`/`MAZE`）、巡航速度滑块（`0.08–0.40 m/s`，默认 `0.18 m/s` + `Apply speed` 发送 `SPEED`）、自由命令输入框（默认 `ROUND,1.75,2.45`）以及 `Send Cmd`、`RETURN`、`STOP`、`RESET` 按钮；右上角 `View 5 x 5 m` / `View +/-5 m` 可在 `±5 m` 与 `±2.5 m` 视野间切换。
- **诊断区**：下方显示 IMU 航向/角速度与数据年龄、最新固件 ACK、共享 I2C (`B`)、传感器健康 (`S`)、队列深度 (`Q`)、通用事件 (`D`) 与 7 个任务的轮换统计 (`T`)。指令语义详见 `STM32_Project/README_HARDWARE.md`。

各帧使用 ASCII、逗号分隔、LF (`\n`) 结束。`N`、`P`、`I` 各有独立 32 位序列号；分包、合包和超长坏帧（默认上限 512 字节）由有界流解析器处理，MCU 重启时自动重置序列与历史状态。日志原样保留收到的原始字节。

| 帧 | 字段（不含首字母） |
| --- | --- |
| N | seq,ms,cmd_id,state,x_mm,y_mm,theta_mrad,target_x_mm,target_y_mm,waypoint,fault |
| A | cmd_id,status,reason |
| P | seq,ms,angle_cdeg,distance_mm,quality,new_scan |
| I | seq,ms,heading_cdeg,gz_cdps |
| M | epoch,row,dx_mm,dy_mm,cell_mm,center,scan_age_ms,cells |
| U | epoch,dx_mm,dy_mm,cell_mm,center,scan_age_ms,tokens |
| B | ms,imu_acquisitions,oled_acquisitions,imu_max_wait_ticks,oled_max_hold_ticks,completed,timeouts,recoveries |
| S | ms,imu_timer_triggers,imu_completed,imu_failed,sem_coalesced,imu_calibrated,oled_status |
| Q | ms,lidar_depth,lidar_capacity,cmd_depth,cmd_capacity,path_depth,path_capacity,cmd_full,path_backpressure |
| T | ms,task_id,name,priority,stack_bytes,wakes,max_period_us,max_elapsed_us,max_jitter_us,deadline_misses,min_free_stack_bytes |
| D | ms,event,...（如 `HOME`、`MAZE_ROUTE`、`MAZE_PATH`、`MAZE_LEG`、`GOAL_CLAMPED`、`GOAL_CHECK`、`MAZE_RECOVER`、`EXIT_REACHED`、`BTN_K1_ROUND`、`BTN_K2_RETURN`） |

`D`、`Q`、`B`、`S` 保留原始文本字段便于扩展，`T` 按任务 ID 保存最新记录；Demo 模式的界面标题与状态明确标注为模拟数据。

固件构建与测试（在对应目录执行）：

```powershell
# 1. 编译 STM32 固件（在 Code/STM32_Project 目录）
python -B tools/build.py --gcc 'D:/toolchain/bin/arm-none-eabi-gcc.exe'
# 额外板级宏按实际硬件设置，例如：
python -B tools/build.py --define W4_OLED_CONTROLLER=1 --define W4_OLED_ADDR7=0x3c --define W4_OLED_WIDTH=128 --define W4_OLED_HEIGHT=64

# 2. 运行 PC 单元测试（在 Code/PC_Applications 目录）
python -B tools/test_python.py

# 3. 运行 Cortex-M4 仿真固件回归（在 Code/STM32_Project 目录）
python -B tests/run_cortex_tests.py
```

ARM 编译器也可通过 `ARM_GCC` 环境变量或 `PATH` 指定，未指定时 `tools/build.py` 会自动搜索工程/父目录 `.tools`、STM32CubeIDE 及常见独立工具链目录。默认输出为 `STM32_Project/build/maze/Week4_Integrated.{elf,hex,bin}`，构建命令与诊断记录在 `STM32_Project/build/maze/build.log`。

- `PC_Applications/tools/test_python.py`：运行 39 项 PC 端测试（覆盖协议编解码、命令范围校验、5×5 迷宫格转换、增量地图 `U`/`M` 解析、MCU 重启复位、断流命令处理与构建脚本搜索），无需 GUI/BLE/Unicorn 依赖。
- `STM32_Project/tests/run_cortex_tests.py`：运行 11 组 Cortex-M4 仿真固件回归（含按键消抖与状态机回归，依赖 ARM GCC、Unicorn 与 pyelftools）。硬件 BLE 吞吐、真实 GUI 交互与物理 I2C 时序仍需实机验证。

接线及实车验收见 `STM32_Project/README_HARDWARE.md`。

## 迷宫导航

加载迷宫固件后，先保持小车静止等待 IMU 完成 200 样本标定，随后使用 `START,gx,gy,DIR`（标准 5×5 迷宫模式，启用隐式外边界 `[-0.25, 3.75]×[-0.25, 3.75] m` 与静态永久墙体记忆）或 `RESET`（原点 `(0, 0)` 自由建图模式）建立新地图。`MAZE,x,y` 与 `ROUND,x,y` 接受当前世界坐标系内每轴 `[-5, +5] m` 的目标（`ROUND` 到达终点后自动返回起点 `HOME`），`RETURN` 可随时抢占当前任务返回初始起点；主板规划成功后返回 `MAZE_ACCEPTED` / `RETURN_ACCEPTED` 并开始执行，`STOP` 沿用既有紧急停车入口，`GOTO` 保留定长直行与正交坐标测试语义。板端同时支持静止状态下 PA0 电位器调速（通过 `SPEED_MMPS_*` ACK 同步更新 PC 端速度显示）以及完成 `START`/`RESET` 后由板端按键 K1（PC4，启动往返）与 K2（PC5，静止/到达后立即返航）触发任务，PC 端自动接收对应 `A`/`D` 帧并同步绘制去程与返程轨迹。

当前地图为 **213×213、每格 0.05 m（5 cm）**，覆盖 `±5.3 m` 范围。`M` 整行帧格式为 `M,epoch,row,dx_mm,dy_mm,cell_mm,center,scan_age_ms,cells`，当前 `cell_mm=50`、`center=106`，每行 213 个字符（`#` 为确认墙、`.` 为已观测自由、`?` 为未知；`scan_age_ms=4294967295` 表示尚未收到有效扫描）。前端同时兼容旧版 49 / 107 字符 `M` 帧。

整行 `M` 帧每 `100 ms` 发送一行，变化行与全图轮询交替发送用于自愈与重连恢复；板上规划直接使用本地共享地图，不等前端传完。断流或故障时前端保留已有历史墙体并标注扫描年龄/状态，不伪造实时性。`RESET` 或 `START` 成功后清空旧墙与轨迹、提升地图 epoch 并丢弃旧版本缓存帧；主板重启同样重建新图。环境或起点变化时请重新发送 `START` 或 `RESET`。

迷宫模式下遇到暂时无路或目标被墙体/残影占据时，主板不轻易以 `FAULT` 终止，而是保持 `PLANNING`、上报 `A,id,WAIT,原因`（如 `NO_ROUTE`、`GOAL_BLOCKED`、`STUCK_LIMIT`）并在收到新扫描后按至少 300 ms 间隔持续重规划；恢复通行后回报 `MAZE_RESUMED` / `RETURN_RESUMED`。`FAULT` 码保留用于诊断与传统 `GOTO` 模式（`1` 传感器/位姿失效、`2` 任务超时、`3` 非法路径点、`4` 路径下发超时、`5` 堵转、`8` 对齐超时、`9` 雷达扫描过期、`10` 无可用路径、`11` 路径投影无效）。

### 增量地图帧 (`U`) 与物理尺寸栅格渲染

固件在保留 `100 ms` `M` 整行自愈扫描的同时，每 `50 ms` 推送紧凑的 RLE 增量帧 `U,epoch,dx_mm,dy_mm,cell_mm,center,scan_age_ms,tokens`（仅发送发生变化的墙格与自由格游程，如 `106:96+21.;106:118#`，配合 `20 Hz` `P` 帧将 BLE 总带宽控制在 `~4.3–5.0 KB/s`）。前端 `monitor.py` 使用 `imshow(..., interpolation='nearest', origin='lower')` 按真实 5 cm 物理网格尺寸增量绘制 RGB 地图（20 FPS），避免固定像素散点造成的墙体视觉加厚。
