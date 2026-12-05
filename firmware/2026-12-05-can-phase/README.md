# 500 Hz 合帧错峰固件

这些 HEX 对应 2026-12-05 台架联测后保留的固件。H7 版本是六节点合帧台架固件，上电停机，使用两组交替发送和修正后的反馈时间戳检查。

| 文件 | 目标 |
|---|---|
| `h7-six-node-500hz-phase.hex` | STM32H723 主控 |
| `4015-id1-reference.hex` | 4015 ID 1，反馈同步基准 |
| `4015-id2-id6-followers.hex` | 4015 ID 2、ID 6 |
| `4015-id5-late-slot.hex` | 4015 ID 5 |
| `2808-id3-follower.hex` | 2808 ID 3 |
| `2808-id7-gap-slot.hex` | 2808 ID 7 |

4015 和 2808 的 HEX 都只包含应用区。刷写时保留现有 CAN ID 和电角度校准页 `0x0800F000–0x0800FFFF`，使用按扇区擦除的方式。每块板的校准值在板端保存。固件文件用 [SHA256SUMS](SHA256SUMS) 校验。

[联测报告](../../docs/bench/2026-12-05-can-phase.md)
