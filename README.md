# MyLegwheel

基于 **STM32H723 + FreeRTOS** 的六电机轮腿机器人（Wheel-Legged Robot）嵌入式控制固件，采用 **六状态 LQR 平衡控制 + 虚拟模型控制（VMC）五连杆腿部运动学 + FOC CAN 组群电流控制**。

---

## 核心特性

- **双工具链开源构建**：同时支持 **CMake + `arm-none-eabi-gcc`** 与 **Keil MDK-ARM (ARM Compiler 6)**。
- **模块化分层架构**：清晰隔离 `BSP`（硬件外设与传感器驱动）、`Algorithms`（姿态解算/PID）、`Control`（纯 C 运动学与 LQR 增益内核）、`App/Protocol`、`App/Services`、`App/Tasks`。
- **六状态原生 LQR + 平衡偏置观测**：5 ms 控制周期，支持分段腿长增益插值、速度参考整形、原地转向 Yaw PI、低速停车漂移补偿与安全跌倒保护。
- **五连杆虚拟腿 VMC**：双腿轴向支撑前馈 + 腿长速度 PI + 局部摆角 PD + 左右差动摆角同步，经雅可比转置 $J^T$ 映射为关节力矩。
- **高速 FOC CAN 通信**：FDCAN 经典帧，支持六电机 1 kHz 错峰反馈与 500 Hz 双组目标电流下发，具备超时/Bus-Off 故障停机与自动恢复门禁。
- **遥测与黑匣子记录**：支持 ANO v7 串口/USB 实时波形遥测，以及主控预留 Flash 扇区（`0x080C0000`）的启动至停机全过程 50 Hz 数据记录。

---

## 硬件拓扑

| 模块 | 规格 / 接口 | 说明 |
| :--- | :--- | :--- |
| 主控 MCU | STM32H723VGTx (Cortex-M7, 400 MHz) | 768 KB 固件 Flash + 256 KB 预留日志 Flash |
| IMU | BMI088 (SPI + DWT 时间基准) | Mahony AHRS 姿态解算 |
| 关节电机 (×4) | 4015 FOC 驱动节点 (CAN ID: 1, 2, 5, 6) | 左前 LF=1, 左后 LR=2, 右前 RF=5, 右后 RR=6 |
| 轮毂电机 (×2) | 2808 FOC 驱动节点 (CAN ID: 3, 7) | 左轮=3, 右轮=7，轮半径 `0.026 m` |
| 遥控器 | SBUS 接收机 (UART DMA) | CH5 三段开关安全解锁，CH1 转向，CH2 前后，CH4 腿高 |
| 遥测与交互 | USART1 / USB CDC + RGB LED + 蜂鸣器 | 115200 8N1 ANO v7 协议 |

---

## 目录结构

```text
MyLegwheel/
├── Algorithms/          # 通用数学与算法（Mahony AHRS, PID）
├── App/
│   ├── Protocol/        # 协议编解码（SBUS、遥控指令、ANO v7 遥测）
│   ├── Services/        # 业务服务（FOC 电机管理、关节标定、Flash 日志、声光反馈）
│   └── Tasks/           # FreeRTOS 任务与分层控制模块
│       ├── Inc/         # 领域拆分配置（hardware / leg / balance）与任务接口
│       └── Src/         # 拆分为 task / balance / dual_hold / actuator / bench / observer
├── BSP/                 # 板级支持包（BMI088, DWT, FDCAN, SBUS, SPI, TIM, UART）
├── Control/WheelLeg/    # 轮腿核心控制律与运动学（五连杆 leg_pos, LQR 增益表 lqr_k）
├── Core/                # STM32CubeMX 硬件初始化与中断入口
├── Drivers/             # STM32H7 HAL & CMSIS 驱动
├── Middlewares/         # FreeRTOS & STM32 USB Device 库
├── USB_DEVICE/          # USB CDC 配置
├── MDK-ARM/             # Keil uVision 工程与分散加载文件
├── cmake/               # GCC 工具链配置与 STM32H723 链接脚本
├── models/lqr/          # MATLAB/LQR 建模参数与增益生成脚本
├── scripts/             # 构建、布局检查、CAN 诊断、遥测与日志导出脚本
├── tests/               # PC 端 C 单元测试与回归套件
├── docs/                # 架构设计与实机调试指南
└── CMakeLists.txt       # 跨平台 CMake 构建入口
```

---

## 快速构建

### 方式一：CMake + `arm-none-eabi-gcc`（推荐开源构建）

需要安装 `arm-none-eabi-gcc`、`cmake`（>= 3.20）与 `ninja`：

```bash
cmake -B build/gcc -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake \
  -DMYLEGWHEEL_PROFILE=foc-group

cmake --build build/gcc
```

构建产物位于 `build/gcc/MyLegwheel.elf` / `.hex` / `.bin`。

### 方式二：Keil MDK-ARM (ARM Compiler 6)

直接打开 `MDK-ARM/MyLegwheel.uvprojx` 编译，或通过命令行脚本无头构建：

```bash
python scripts/build_keil.py --profile foc-group
```

产物位于 `build/foc-group/H723_foc_group.hex`。

### 支持的构建配置（Profile）

| Profile | 说明 |
| :--- | :--- |
| `foc-group` | **默认整车固件**：六电机 CAN 组群电流控制 + 完整 LQR/VMC + 声光提示 |
| `foc-group-bench` | 台架通信测试镜像：保留 SWD 显式使能入口，不运行姿态闭环 |
| `foc-current` | 独立节点电流控制后端 |
| `read-only` | 只读诊断镜像：禁用所有电机指令下发，仅采集 IMU/编码器/遥测 |

---

## 测试与代码规范检查

本仓库包含工程布局检查脚本与 PC 端主机回归测试（依赖 `gcc` 和 `python3`）：

```bash
# 1. 检查 Keil 文件注册、命名规范（snake_case）与头文件守卫
python scripts/check_project_layout.py

# 2. 运行核心算法与服务主机测试
python tests/verify_lqr_kernel.py
python tests/verify_sbus.py
python tests/verify_mahony_angles.py
python tests/verify_foc_current.py
python tests/verify_board_feedback.py
```

---

## 文档导航

- [系统架构与模块说明](docs/architecture.md)：任务调度、控制数据流、配置文件拆分与内存布局
- [实机调试与安全启动指南](docs/commissioning.md)：关节标定、SBUS 映射、CH5 安全解锁与 Flash 日志读取
- [开源架构重构日志](docs/architecture_refactoring_log.md)：从个人调试工程到规范开源仓库的完整重构细节与对比

---

## 开源协议

本项目基于 [LICENSE](LICENSE) 开源。
