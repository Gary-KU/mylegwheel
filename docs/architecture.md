# 系统架构与模块说明

## 1. 分层设计

固件遵循自底向上的清晰分层，控制核心算法与 RTOS/外设驱动解耦：

```text
+-------------------------------------------------------------------+
| App/Tasks (5 ms 主控任务, IMU 任务, CAN 收发任务)                  |
|   wheel_leg_task.c      -> 状态机 (FSM)、安全停机、遥控解锁、采样  |
|   wheel_leg_balance.c   -> LQR 平衡、参考整形、停车补偿、Yaw PI    |
|   wheel_leg_dual_hold.c -> 支撑前馈、腿高 PI、摆角同步、J^T 映射   |
|   wheel_leg_actuator.c  -> 供电模型、Nm->电流/电压限幅映射         |
|   wheel_leg_bench.c     -> 台架隔离诊断模式（单腿/轮测/组群台架）  |
|   wheel_leg_observer.c  -> 传感器融合与六状态观测器                |
+-------------------------------------------------------------------+
| Control/WheelLeg (纯 C 数学核心) & Algorithms (Mahony AHRS, PID)   |
+-------------------------------------------------------------------+
| App/Services (motor_foc, joint_calibration, sbus_receiver, flash) |
| App/Protocol (sbus_decoder, sbus_sticks, robot_motion_command,    |
|               ano_v7, robot_telemetry)                            |
+-------------------------------------------------------------------+
| BSP (BMI088, DWT, FDCAN, SBUS, SPI, TIM, UART) & STM32H7 HAL      |
+-------------------------------------------------------------------+
```

## 2. 配置文件拆分

原单体配置头已按领域拆分为三个独立头文件，并由 `App/Tasks/Inc/wheel_leg_config.h` 统一汇总：

| 文件 | 职责 |
| :--- | :--- |
| `App/Tasks/Inc/wheel_leg_config.h` | 编译期特性开关（`ROBOT_NATIVE_LQR`、台架模式宏）与总入口 |
| `App/Tasks/Inc/robot_hardware_config.h` | CAN 节点 ID、轮半径、供电模型、IMU 轴向与极性、SBUS 开关端点 |
| `App/Tasks/Inc/leg_control_config.h` | 虚拟腿目标长度、轴向支撑前馈、腿高 PI、摆角 PD、差动同步与跌倒保护阈值 |
| `App/Tasks/Inc/balance_control_config.h` | LQR 缩放、停车漂移补偿、速度参考整形、Yaw PI、启动渐入与台架预设 |

## 3. 主控 5 ms 控制数据流

1. **反馈观测** (`wheel_leg_observer.c`)：读取 BMI088 姿态角/角速度、四关节编码器与两轮速，经五连杆正运动学 (`Control/WheelLeg/Src/leg_pos.c`) 计算虚拟腿长 $L_0$、摆角 $\theta$ 及雅可比矩阵 $J$。
2. **遥控与状态机** (`wheel_leg_task.c`)：校验 SBUS 链路与 CH5 解锁状态，执行 `OFF -> PREPARE -> RAMP -> NORMAL` 启动流程；发生通信超时、Bus-Off、开叉超限或机身倾角超限时立即停机清零。
3. **平衡 LQR 与运动参考** (`wheel_leg_balance.c`)：结合当前腿长查表/插值计算 2×6 增益矩阵 $K(L_0)$ (`Control/WheelLeg/Src/lqr_k.c`)，输出轮力矩 $T_w$ 与共享虚拟腿摆角力矩 $T_p$，并叠加 Yaw 差动力矩。
4. **双腿支持与同步** (`wheel_leg_dual_hold.c`)：合成轴向支撑力 $F$（前馈 + 腿高 PI）与左右摆角力矩（共享 LQR + 差动同步 + 局部 PD），经 $J^T$ 转换为四路关节目标力矩。
5. **执行器映射与下发** (`wheel_leg_actuator.c` & `motor_foc.c`)：根据限流/限压约束映射目标电流，按 CAN 组群错峰发送。

## 4. STM32H723 内存布局

Keil (`MDK-ARM/MyLegwheel.sct`) 与 GCC (`cmake/STM32H723VGTx_FLASH.ld`) 保持完全一致的分区映射：

| 区域 | 起始地址 | 大小 | 用途 |
| :--- | :--- | :--- | :--- |
| `FLASH` | `0x08000000` | 768 KiB | 固件代码与只读常量 |
| `FLASH_LOG` (预留) | `0x080C0000` | 256 KiB | Bank1 Sector 6/7，断电保存的启动/故障黑匣子日志 |
| `DTCMRAM` | `0x20000000` | 128 KiB | 常规 `.data` / `.bss`、FreeRTOS 堆与栈 |
| `LED_DMA` (AXI SRAM) | `0x24000000` | 1 KiB | RGB LED PWM DMA 缓冲区 (`.led_dma`) |
| `SBUS_DMA` (AXI SRAM) | `0x24000400` | 1 KiB | SBUS UART DMA 接收缓冲区 (`.sbus_dma`) |
| `LQR_REC` (AXI SRAM) | `0x24001000` | 256 KiB | 高频运行轨迹环形缓冲 (`.bss.lqr_record`) |
