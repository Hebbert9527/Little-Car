# Team 30 — Fully Embedded 2D-LiDAR Autonomous Mobile Robot (AMR)

EBU6470U Embedded Systems Design 团队项目完整代码提交包（STM32F446RE + FreeRTOS 嵌入式自主迷宫导航固件与 PC 实时遥测可视化前端）。全部感知（Sense）、定位建图与规划（Think）以及闭环运动控制（Act）均在 NUCLEO-F446RE 板端实时运行，PC 前端仅用于蓝牙/串口遥测可视化、控制指令下发与诊断监控。

---

## 1. Directory Structure / 目录结构

```text
Code/
├── README.md                          # 本文档：总体结构、代码归属、构建与运行说明
├── STM32_Project/                     # 完整的 STM32F446RE + FreeRTOS 嵌入式固件工程
│   ├── .project / .cproject           # STM32CubeIDE 工程配置（可直接导入）
│   ├── STM32F446RETX_FLASH.ld         # Flash 链接脚本
│   ├── STM32F446RETX_RAM.ld           # RAM 链接脚本
│   ├── README_HARDWARE.md             # 硬件接线、引脚定义、任务配置与验收说明
│   ├── Core/                          # STM32 启动代码、180 MHz 时钟、板级外设与双路编码器初始化
│   ├── week4/                         # 核心应用固件（FreeRTOS 7 任务、SLAM/ICP、A* 规划、运动控制、ADC 调速与按键控制）
│   ├── Drivers/                       # [第三方] STMicroelectronics STM32F4xx HAL & ARM CMSIS
│   ├── Middlewares/                   # [第三方] FreeRTOS Kernel & CMSIS-RTOS v2
│   ├── third_party/NoeticMaze/LICENSE # [第三方] NoeticMaze 算法参考 MIT 许可
│   ├── tools/build.py                 # ARM GCC 一键构建脚本
│   └── tests/                         # Cortex-M4 仿真固件回归测试套件（11 组）
└── PC_Applications/                   # PC 监控、可视化与远程控制前端
    ├── launch_frontend.cmd            # Windows 一键启动器（BLE / 串口 / Demo / 环境安装）
    ├── monitor.py                     # 实时地图/雷达点云可视化、迷宫快捷控制与诊断监控 GUI
    ├── protocol.py                    # 有界 ASCII 流解析器与控制命令编码库
    ├── requirements.txt               # Python 依赖声明（matplotlib / pyserial / bleak）
    ├── README_PC.md                   # PC 前端交互、遥测帧协议（N/A/P/I/M/U/B/S/Q/T/D）详细说明
    ├── tools/                         # run.ps1、setup_pc.ps1、prepare_tk.ps1、test_python.py
    └── tests/                         # PC 协议、前端状态机与构建脚本单元测试（39 项）
```

---

## 2. Software Architecture & Ownership / 代码归属与第三方库区分

按照项目要求，下表明确区分**团队原创代码**、**基于模板/开源算法改造的代码**与**第三方库**：

| 路径 | 归属类别 | 说明 |
| --- | --- | --- |
| `STM32_Project/week4/Inc/*.h` & `Src/*.c`（除 `w4_noetic_*` 外） | **团队原创（Team 30 Original）** | FreeRTOS 7 任务调度与运行时监控（`w4_rtos.c`、`w4_runtime.c`、`w4_queues.c`）、I2C1 互斥共享总线与故障恢复（`w4_i2c_bus.c`）、MPU-6500 100 Hz 采样与 Z 轴零偏标定（`w4_imu_rtos.c`、`mpu6500.c`、`w4_yaw_calibration.c`）、SSD1306 分块刷新（`w4_oled.c`）、RPLIDAR C1 循环 DMA 接收与解析（`lidar_dma.c`、`lidar_parser.c`）、5 cm 213×213 占据栅格 SLAM 与正则化 3-DOF 点到线 ICP 定位（`w4_maze.c`、`w4_pose_single.c`）、差速轮速度闭环与前馈标定（`w4_control.c`、`w4_motor.c`、`w4_wheel_speed.c`、`w4_calibration.c`）、PA0 电位器静止调速（`w4_adc_ui.c`）、PC4/PC5 实体按键 K1/K2 消抖控制（`w4_button_ui.c`）、蓝牙遥测与 RLE 增量地图传输（`w4_integration.c`、`w4_bt_rx.c`）及安全故障处理（`w4_fault.c`）。 |
| `STM32_Project/week4/Src/w4_noetic_*.c` 及对应头文件（`Cstar_map_core.h`、`planner_config.h`、`planner_algo.h`、`path_smoother.h`、`priority_queue.h`、`w4_noetic_motion.h`） | **参考开源并深度改造（Adapted / Modified by Team 30）** | 参考 NoeticMaze（MIT License）的 A* 与路径平滑思路，由团队面向 STM32F446RE 内存限制与 5 cm 物理栅格重新实现，新增三层软膨胀、历史路径亲和、静态迷宫永久墙体记忆、隐式外边界、终点安全吸附、速度自适应过弯及碰墙斜退脱困逻辑。 |
| `STM32_Project/Core/` | **基于 STM32CubeMX 模板修改（Generated + Team 30 Modified）** | 启动文件与 HAL 默认模板基础上，由团队编写 `week3_board.c`（USART1/USART3 DMA、I2C1、TIM4/TIM12 PWM、TIM5 100 Hz 触发）与 `w4_encoder_ab_diag.c`（TIM3/TIM8 双路硬件正交编码器初始化）。 |
| `STM32_Project/tools/build.py`、`STM32_Project/tests/` | **团队原创（Team 30 Original）** | 跨平台 ARM GCC 构建脚本与 11 组 Cortex-M4 仿真回归测试（含按键消抖/状态机及 25 阶段迷宫闭环仿真）。 |
| `PC_Applications/`（全部文件） | **团队原创（Team 30 Original）** | 完整 PC 实时 SLAM 地图与点云监控前端、ASCII 协议流解析器、一键启动/环境配置脚本及 39 项单元测试。 |
| `STM32_Project/Drivers/` | **第三方库（Third-Party, Unmodified）** | STMicroelectronics STM32F4xx HAL Driver 与 ARM CMSIS。 |
| `STM32_Project/Middlewares/Third_Party/FreeRTOS/` | **第三方库（Third-Party, Unmodified）** | FreeRTOS 内核与 CMSIS-RTOS v2 封装层。 |

---

## 3. Dependencies / 环境依赖

- **STM32 固件构建与烧录**：
  - Arm GNU Toolchain（`arm-none-eabi-gcc`）或 STM32CubeIDE（`build.py` 会自动搜索常见安装路径，也可通过环境变量 `ARM_GCC` 或 `--gcc` 指定）
  - Python 3.10+
  - STM32CubeProgrammer (`STM32_Programmer_CLI.exe`) 或 STM32CubeIDE 用于 ST-LINK 烧录
- **PC 前端运行**：
  - Windows + Python 3.10+（需包含标准库 `tkinter`）
  - 第三方 Python 包（见 `PC_Applications/requirements.txt`）：`matplotlib>=3.8,<4`、`pyserial>=3.5,<4`、`bleak>=0.22,<4`
  - 注：PC 单元测试（`tools/test_python.py`）仅依赖 Python 标准库，无需安装上述 GUI/BLE 包。
- **可选：Cortex-M4 仿真固件回归**：
  - `arm-none-eabi-gcc`、`unicorn`、`pyelftools`

---

## 4. Build, Flash & Run Instructions / 构建、烧录与运行

### 4.1 编译 STM32 生产固件

在 `Code/STM32_Project` 目录运行：

```powershell
python -B tools/build.py
```

默认启用生产宏 `-DUSE_HAL_DRIVER -DSTM32F446xx -DW4_ENABLE_RTOS -DW4_MAZE -DW4_CALIBRATED -DW4_LIDAR_RANGE_OFFSET_M=0.258f`，输出至 `STM32_Project/build/maze/Week4_Integrated.{elf,hex,bin}`。也可将 `Code/STM32_Project` 直接导入 STM32CubeIDE。

### 4.2 烧录固件（ST-LINK）

```powershell
STM32_Programmer_CLI.exe -c port=SWD mode=UR reset=HWrst -w STM32_Project\build\maze\Week4_Integrated.hex -v -rst
```

### 4.3 安装依赖并启动 PC 前端

**方式一：双击一键启动器（推荐）**

打开 `Code/PC_Applications/` 并双击 `launch_frontend.cmd`：
- 首次在无依赖环境运行时，输入 **`5`** 自动创建本地 `.venv` 并安装 `requirements.txt`；
- 安装完成后（或系统 Python 已安装依赖），选择：
  - **`1`**：连接默认 BLE 蓝牙地址（`C4:25:01:17:00:02`）
  - **`2`**：连接自定义 BLE 蓝牙地址
  - **`3`**：列出并连接串口 COM 口（921600 bps）
  - **`4`**：启动离线 Demo 演示模式

**方式二：命令行运行（在 `Code/PC_Applications` 目录）**

```powershell
# 安装依赖（可选，创建本地 .venv）
.\tools\setup_pc.ps1
# 或直接安装到当前 Python：
python -m pip install -r requirements.txt

# 启动前端
.\tools\run.ps1 -Mode Live -BleAddress C4:25:01:17:00:02
.\tools\run.ps1 -Mode Live -Port COM5
.\tools\run.ps1 -Mode Demo
```

### 4.4 运行回归测试

```powershell
# 1. PC 协议/前端/构建脚本单元测试（39 项，在 Code/PC_Applications 目录）
python -B tools/test_python.py

# 2. Cortex-M4 固件仿真回归（11 组，在 Code/STM32_Project 目录，需 arm-none-eabi-gcc + unicorn + pyelftools）
python -B tests/run_cortex_tests.py
```

---

## 5. Additional Documentation / 详细文档

- 硬件引脚接线、I2C1 共享互斥机制、7 任务配置与上板验收清单：参见 `STM32_Project/README_HARDWARE.md`
- PC 界面操作、5×5 迷宫快捷控制与完整遥测协议帧格式：参见 `PC_Applications/README_PC.md`
