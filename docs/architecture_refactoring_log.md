# 开源架构重构日志（Architecture Refactoring Log）

本文记录将 `MyLegwheel` 从个人高频调试工作区整理为规范开源嵌入式项目的完整演进过程与设计思考，供关注轮腿机器人固件工程化的开发者参考。

---

## 一、重构前的典型痛点

1. **仓库卫生差**：根目录堆满 13 个临时 `before_*.zip` 与历史备份脚本；`backups/`、`diagnostics/`、`projects/` 嵌套工程与 Simulink 缓存混在工作区中；`scripts/` 包含 77 个按日期/单次实验命名的一次性脚本。
2. **上帝文件（God File）与强耦合**：
   - `App/Tasks/Src/wheel_leg_task.c` 高达 **2,825 行**，同时承担 5 ms RTOS 调度、遥控安全解锁、LQR 平衡、停车漂移补偿、双腿支撑/同步、执行器限幅映射与台架诊断。
   - `App/Tasks/Inc/wheel_leg_config.h` 高达 **446 行**，将硬件引脚/CAN ID/电机极性与控制算法增益、安全限幅、历史调参注释混写在一起。
3. **工具链锁定**：仅支持 Keil MDK-ARM (`ARMCLANG`)，`Algorithms/Attitude/Src/mahony_ahrs.c` 直接调用 ARMCC 专属内建函数 `__sqrtf`，无开源社区通用的 CMake + `arm-none-eabi-gcc` 构建方案与 CI。
4. **文档门槛高**：`README.md` 体积 72 KB，内容为倒序排列的个人调试流水账，缺少硬件拓扑、目录树、编译步骤与安全启动说明。

---

## 二、分步重构与设计原则

### Step 1：仓库瘦身与工具精简（`chore(repo)`）
- 将所有非源码历史备份、实机日志、LMPC 仿真缓存与 68 个一次性实验脚本移出仓库独立归档。
- `scripts/` 收敛为 9 个可复用核心工具（构建、布局校验、Keil 选项同步、LQR 系数更新、CAN 探测/上位机、遥测解码、Flash 日志读写）。
- 规范 `.gitignore`，隔离个人 IDE 布局文件（`*.uvguix.*`、`DebugConfig/`、`.vscode/`）与构建产物。

### Step 2：按领域拆分配置头（`refactor(config)`）
遵循**变化原因分离原则**（硬件换型 vs 腿部调参 vs 平衡控制）：

| 拆分前 | 拆分后 | 职责 |
| :--- | :--- | :--- |
| `wheel_leg_config.h` (446 行) | `robot_hardware_config.h` (52 行) | CAN ID、轮半径、供电模型、IMU/轮子极性、SBUS 端点 |
| | `leg_control_config.h` (102 行) | 虚拟腿高、轴向支撑、腿高 PI、摆角 PD、差动同步与跌倒保护 |
| | `balance_control_config.h` (202 行) | LQR 比例、停车漂移补偿、速度参考整形、Yaw PI 与启动渐入 |
| | `wheel_leg_config.h` (35 行) | 编译期模式开关与统一汇总入口（保持向下兼容） |

### Step 3：拆解 2,825 行上帝文件（`refactor(control)`）
按控制数据流将 `wheel_leg_task.c` 拆分为 5 个高内聚、低耦合的 C 模块，并通过内部接口头 `App/Tasks/Inc/wheel_leg_internal.h` 显式声明跨模块依赖：

| 模块 | 行数 | 单一职责 |
| :--- | :---: | :--- |
| `wheel_leg_task.c` | 551 | 5 ms 任务调度入口、状态机、遥控安全解锁、故障停机与黑匣子采样 |
| `wheel_leg_balance.c` | 1,214 | 原生/兼容 LQR 平衡控制、运动参考整形、停车漂移学习与 Yaw PI |
| `wheel_leg_dual_hold.c` | 599 | 双腿轴向支撑、腿高 PI、摆角 PD、左右差动同步与 $J^T$ 力矩映射 |
| `wheel_leg_actuator.c` | 205 | 供电电压模型与力矩到电流/电压限幅输出 |
| `wheel_leg_bench.c` | 276 | 台架隔离诊断模式（轮子单测、单腿 PD、组群台架） |

**工程验证**：
- 跨模块共享状态严格收敛至极少数显式符号，30+ 内部控制状态保持 `static` 文件级私有。
- 同步更新 Keil `.uvprojx`/`.uvoptx` 与 26 个 PC 端主机回归测试脚本。
- 重构后 ARMCLANG 编译产物的静态内存段（`RO-data=6364`, `RW-data=2504`, `ZI-data=380176`）与重构前**逐字节一致**。

### Step 4：开源构建系统与 CI（`build(cmake)`）
- 新增 `cmake/arm-none-eabi-gcc.cmake` 交叉编译工具链与 `cmake/STM32H723VGTx_FLASH.ld` 链接脚本，与 Keil 分散加载文件保持 1:1 分区对齐（包括 `0x080C0000` 256 KiB 预留 Flash 日志区与 AXI SRAM DMA/轨迹段）。
- 新增根级 `CMakeLists.txt`，支持 `foc-group` / `foc-group-bench` / `foc-current` / `read-only` 四个构建 Profile。
- 在 `Algorithms/Attitude/Src/mahony_ahrs.c` 中消除 ARMCC 专属 `__sqrtf` 锁定，兼容标准 GCC FPU `sqrtf`。
- 新增 `.github/workflows/ci.yml`，在每次 Push/PR 自动执行布局规范检查、PC 主机单测与 `arm-none-eabi-gcc` 交叉编译。

### Step 5：重构开源文档（`docs`）
- 将 72 KB 个人调试流水账重写为面向社区的 `README.md`、`docs/architecture.md` 与 `docs/commissioning.md`，让外部开发者在 5 分钟内理清硬件拓扑、软件分层、编译烧录与安全启动流程。
