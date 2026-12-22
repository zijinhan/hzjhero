# 双 pitch 迁移验证

本机回归测试（需要 Python 3 和 GCC）：

```powershell
python UniversalGimbal/Tests/test_pitch_control.py
```

测试直接组合生产代码中的 PID、DM4310 驱动、pitch 闭环和目标状态机，替换 HAL/CAN/RTOS；不连接硬件。覆盖：

- 使能失败重试，首次只发送使能帧，失能帧和零力矩。
- A 等待两轴在线、固定编码值回位、稳定等待、同量目标增量及松杆保持。
- A 任一电机反馈超时，两轴零力矩；恢复后重新回位。
- B 大 pitch 保持失能瞬间的角度，小 pitch 使用外部 IMU。
- 姿态和角速度分别超时，反馈恢复后重新锁存；拒绝非有限数值。
- 手动调试、NUC 单位未确认、NUC 度/弧度四种配置及输出力矩限幅。

## 当前配置

`RobotConfig.h` 的电机 ID、PID、方向、回位编码、MIT 量程、重力补偿均按参考工程 `RMUL_hero` 迁移。电机接本板 CAN1；yaw 电流仍通过 CAN2 转发给底盘。

- 大 pitch：Rx/Tx 都是 `0x000`；小 pitch：Rx/Tx 都是 `0x001`。
- A：原 PAD 拨杆位置，先回 `16224/22456`，再由 pitch 摇杆同量增量控制。
- B：原 COMPUTER 拨杆位置，大 pitch 保持；参考工程当前 `DEBUG_STATE_B_MANUAL_CTRL=1`，小 pitch 摇杆映射中心 ±10 度。
- CAN2 `0x047` 后四字节是 pitch 角度（度），`0x046` 后四字节是 pitch 角速度（度/秒），均为小端 IEEE-754 float。DLC 必须为 8。两路时间戳都有效且不超 100 ms，B 小 pitch 才闭环。
- 如需启用 NUC pitch：先确认协议单位，将 `PITCH_NUC_INPUT_UNIT` 改为 `1`（度）或 `2`（弧度），再关闭 `DEBUG_STATE_B_MANUAL_CTRL`。默认单位 `0` 不执行 NUC pitch 指令；本次没有改 NUC 字节协议。

Yaw 原角度/速度控制器保留；依赖旧 GM6020 惯量辨识的 FORCE_CONTROL 目前给零电流。

测试和 Keil 构建不验证实机安装方向、机械行程与稳定性。参考工程没有提供这两个达妙的机械软限位，原 GM6020 的 8192 编码限位不再用于达妙；首次接机构前需要核对行程。
