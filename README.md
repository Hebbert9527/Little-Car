# Little-Car (STM32F446RE + FreeRTOS + PC Monitor)

基于 STM32F446RE、FreeRTOS 与 PC 监控前端的自主迷宫导航小车工程，包含 STM32 生产固件源码、PC 可视化与控制工具、ARM 固件构建脚本以及 PC/Cortex-M4 回归测试套件。

## 目录结构

- `EBU6470U_TeamProjectBrief_v2.pdf`：项目任务书。
- `coding/`：最终交付工程目录：
  - `coding/launch_frontend.cmd`：一键启动 PC 可视化与控制前端（支持默认 BLE、自定义 BLE、串口、离线 Demo）。
  - `coding/codingday4_work/run_cortex_tests.py`：基于 Cortex-M4 仿真的生产固件软件回归测试入口（10 组，含 25 阶段迷宫闭环仿真）。
  - `coding/codingday4_work/firmware_source/`：活动 STM32F446RE 固件与 PC 前端工程：
    - `Core/`：STM32 时钟（180 MHz）、PWM（TIM4/TIM12）、双路正交编码器（TIM3/TIM8）、板级外设（USART1/USART3/I2C1/TIM5）与异常中断入口。
    - `week4/`：FreeRTOS 7 任务架构与核心业务：
      - 激光雷达 DMA（USART1 460800 bps、10 ms / 250 B 半块、`W4_LIDAR_RANGE_OFFSET_M=0.258f`）与解析；
      - MPU-6500 IMU（100 Hz TIM5 触发、200 样本 Z 轴平面校准、I2C1 互斥共享与快速恢复）；
      - OLED 显示（默认 SSD1306 128×64 `0x3C`，位姿/航向/目标/状态/故障提示）；
      - 5 cm（213×213，覆盖 `±5.3 m`）SLAM 建图（静态迷宫模式启用永久墙体记忆）、240 射线去畸变、正则化 3-DOF 点到线 ICP、碰墙/卡轮斜退脱困、终点安全吸附、规划层隐式 `[-0.25, 3.75]×[-0.25, 3.75] m` 迷宫外边界（在标准 `[0, 3.5]×[0, 3.5] m` 外围预留 `±0.25 m` 起始姿态容差，不显示在前端）、`RETURN` 返回初始位置、自主往返 `ROUND` 与 NoeticMaze A* 规划/平滑/速度自适应控制（默认巡航 `0.18 m/s`，`SPEED` 可调 `0.08–0.40 m/s`）；
      - 蓝牙遥测与命令（USART3 921600 bps；`START,gx,gy[,N|E|S|W]`、`MAZE,x,y`、`ROUND,x,y`、`GOTO,x,y`、`RETURN`、`STOP`、`RESET`、`SPEED,v`、`CAL?...`；`P`/`I`/`N`/`A`/`M`/`U`/`B`/`S`/`Q`/`T`/`D` 帧，BLE 降载至 `~4.3–5.0 KB/s`）。
    - `Drivers/`、`Middlewares/`：STM32F4 HAL 与 FreeRTOS 内核。
    - `pc/`：PC 前端（`monitor.py`、`protocol.py`、`requirements.txt`），支持 `U` 增量帧、`M` 整行自愈、5 cm 物理网格 `imshow` 渲染及 5×5 迷宫格快捷控制。
    - `tools/`：`build.py`（ARM 固件构建）、`run.ps1`、`prepare_tk.ps1`、`setup_pc.ps1`、`test_python.py`。
    - `tests/`：PC 协议/监控回归测试（39 项）与固件传感器/迷宫规划仿真回归测试。
    - `README_HARDWARE.md`、`README_PC.md`：硬件接线/固件配置说明（[README_HARDWARE.md](coding/codingday4_work/firmware_source/README_HARDWARE.md)）与 PC 前端/协议说明（[README_PC.md](coding/codingday4_work/firmware_source/README_PC.md)）。

## 常用命令

### 1. 启动 PC 前端

双击或运行：
```cmd
coding\launch_frontend.cmd
```

### 2. 编译 STM32 生产固件

```powershell
python -B coding\codingday4_work\firmware_source\tools\build.py
```
默认输出至 `coding/codingday4_work/firmware_source/build/maze/Week4_Integrated.{elf,hex,bin}`。

### 3. 烧录固件（ST-LINK）

```powershell
STM32_Programmer_CLI.exe -c port=SWD mode=UR reset=HWrst -w coding\codingday4_work\firmware_source\build\maze\Week4_Integrated.hex -v -rst
```

### 4. 运行回归测试

```powershell
# PC 端回归（39 项）
coding\codingday4_work\firmware_source\.venv\Scripts\python.exe -B coding\codingday4_work\firmware_source\tools\test_python.py

# Cortex-M4 固件软件回归（10 组，含 25 阶段迷宫闭环仿真）
python -B coding\codingday4_work\run_cortex_tests.py
```
