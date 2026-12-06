# 实机调试与安全启动指南

> **安全提示**：首次上电或更换硬件参数后，请务必先使用 `read-only` 镜像确认传感器方向与 CAN 通信正常，并在架空保护状态下测试电机响应。

## 1. 遥控器通道映射（SBUS）

默认值定义在 `App/Tasks/Inc/robot_hardware_config.h` 与 `App/Protocol/Inc/sbus_calibration_config.h`：

- **CH5（索引 4）**：安全使能开关
  - 上挡（`~306`）：使能控制
  - 中挡（`~1000`） / 下挡（`~1694`）：关闭输出
  - **防误触机制**：上电或触发故障保护后，必须先拨回关闭挡（中/下）再拨至上挡，才能重新解锁。
- **CH2**：前后目标速度指令
- **CH1**：左右转向角速度（Yaw）指令
- **CH4**：虚拟腿目标高度调节（腿开叉超过 10° 时自动暂停伸腿）

## 2. 硬件方向与标定检查

1. **构建只读镜像**：
   ```bash
   python scripts/build_keil.py --profile read-only
   ```
   或 CMake：
   ```bash
   cmake -B build/ro -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake -DMYLEGWHEEL_PROFILE=read-only
   cmake --build build/ro
   ```
2. **核对 IMU 姿态符号**：机头向下低头时，检查 `g_wheel_leg` 中的机身俯仰角是否符合预期（极性配置见 `BODY_PITCH_AXIS` / `BODY_PITCH_DIRECTION`）。
3. **核对关节零点与轮速方向**：查看 `App/Services/Inc/joint_calibration_config.h` 中四路关节零点偏置及方向，确认双腿竖直时虚拟腿角接近 $\pi/2$ rad（90°）。

## 3. 常用诊断与日志工具

所有保留的核心工具均位于 `scripts/`：

| 脚本 | 用途 |
| :--- | :--- |
| `scripts/build_keil.py` | 调用 ARMCLANG 无头构建指定 Profile |
| `scripts/check_project_layout.py` | 校验文件注册、命名与头文件守卫 |
| `scripts/sync_keil_file_options.py` | 同步 `.uvprojx` 与 `.uvoptx` 文件清单 |
| `scripts/update_lqr_coefficients.py` | 从 `models/lqr/` 更新 `Control/WheelLeg/Src/lqr_k.c` |
| `scripts/can_bus_probe.py` | CAN 总线节点探测 |
| `scripts/foc_can_host.py` | FOC 驱动上位机测试与通信脚本 |
| `scripts/prepare_lqr_startup_record.py` | 使能主控 Flash 启动日志采集 |
| `scripts/read_lqr_startup_record.py` | 读取并导出 Flash 中的运行/故障日志（JSON/CSV） |
| `scripts/robot_telemetry_protocol.py` | ANO v7 遥测帧解析库 |
