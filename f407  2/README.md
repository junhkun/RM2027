# M3508 电流三角波与 DJI 电机反馈

本工程面向 STM32F407IGHx 的 RoboMaster C 板，通过 CAN1 控制一台 M3508/C620。它把 DJI_motor 库的电机注册、实例 ID 匹配、反馈解析、转速滤波和按电机 ID 分组发送移植到 STM32 HAL。适配后的库接口和实现位于 [dji_motor.h](Core/DJI_motor/dji_motor.h) 和 [dji_motor.c](Core/DJI_motor/dji_motor.c)，HAL 设备类型适配定义在 [dji_motor_hal.h](Core/DJI_motor/dji_motor_hal.h)。上游 `E:/电控/DJI_motor/dji_motor.c/.h` 使用 RT-Thread 设备、定时器及电源任务接口，原始文件保持不变。CAN 中断收到 8 字节标准数据帧后调用 `dji_motot_rx_callback()`，解析后的转速保存在 `motor->measure.speed_rpm`。

## 电机行为

- 当前配置为 C620 ID 1、反馈 ID `0x201`、电流命令帧 `0x200`。修改 `Core/Src/motor_triangle.c` 的 `MOTOR_ID` 可选择 ID 1 到 8。必须与 C620 闪烁次数设置的电调 ID 相同。
- 每 2 ms 调用一次 `dji_motor_control()`，以 500 Hz 发送电流命令。
- 收到反馈后，从 500 开始，每 1 秒线性上升到 1000，再用 1 秒下降回 500，之后循环。命令是在 C620 的电流环参考值单位下发出的，不是安培值。
- 首次收到电机反馈之前输出为零。反馈停止超过 20 ms 或 CAN 进入 bus-off 时，撤销使能并发送零电流。反馈恢复后从 500 重新开始。
- 这是开环电流命令。电机方向和实际运动由电机安装、转速反馈确认。开始前要让电机轴脱离负载并能自由转动，固定好电机和电调。

## C 板 CAN 接线

1. C620 使用与电机匹配的电机相线，并接好电机反馈线。C620 通过 XT30 接合适的电机电源。调试器的 3.3 V 不能为 C620 或电机供电。
2. 将 C 板 **CAN1** 接到 C620 的 CAN 口，`CAN_H` 接 `CAN_H`，`CAN_L` 接 `CAN_L`，两侧共地。此目标的 F407 CAN1 使用 PD0 接收和 PD1 发送。
3. 确认 C620 的 CAN 协议、终端和电调 ID 配置与现有总线一致。断电后再更换电机、电源、ID 或 CAN 接线。
4. 初次测试保持电机空载，固定机体并远离旋转轴。示例接收到反馈后会自动运行，没有独立的启动开关。

> 总线中的 CAN1 `0x200` 电流命令帧由本示例独占。不要同时运行另一个发送同一帧的电机控制器。

## 在 CLion 构建、烧录和调试

1. 在 CLion 打开 `E:/stm project/f407  2/` 目录，等待 CMake 配置完成，然后选择预设 **STM32F407 motor triangle (Debug)**。工具链使用 Arm GNU、CLion 自带 Ninja 和 `E:/OpenOCD` 下的 OpenOCD。
2. 先选择 **F407MotorTriangle** 并 Build。也可以在 CLion Terminal 执行：

   ```powershell
   & 'E:/CLion/CLion 2026.2.2/bin/cmake/win/x64/bin/cmake.exe' --build --preset f407-motor-debug --target F407MotorTriangle
   ```

3. 将 ST-LINK 连到 C 板 SWD 接口，确认板卡供电和 ST-LINK 被电脑识别。在 CLion 运行配置中选择 **Flash firmware** 并 Run，或在 Terminal 执行：

   ```powershell
   & 'E:/CLion/CLion 2026.2.2/bin/cmake/win/x64/bin/cmake.exe' --build --preset f407-motor-debug --target flash
   ```

   OpenOCD 将下载、校验并复位 `cmake-build-f407-motor-debug/F407MotorTriangle.elf`。

4. 首次调试时在 CLion 选择 **F407MotorTriangle**，使用 `Core/Src/motor_triangle.c` 的 `HAL_CAN_RxFifo0MsgPendingCallback()` 行设置断点，再点 Debug。每次反馈帧命中断点后，可在 Watches 加入：

   ```
   motor->measure.speed_rpm
   motor->measure.real_current
   motor->measure.ecd
   motor_feedback_online
   motor_current_command
   motor_tx_count
   motor_tx_errors
   motor_can_esr
   ```

   本示例的 `motor` 是由 `dji_motor_register()` 返回的 DJI 电机实例全局指针；也可在 `dji_motot_rx_callback()` 断点处检查 `dji_motor_obj[0]->measure.speed_rpm`。持续运行时 `speed_rpm` 会随反馈刷新。断点会暂停中断及 CAN 命令，请避免将断点留在电机持续转动测试期间。

## 参数和计算

F407 系统时钟为 168 MHz，APB1 为 42 MHz。CAN1 波特率采用 Prescaler = 3、BS1 = 10 TQ、BS2 = 3 TQ，因此 `42 MHz / (3 × (1 + 10 + 3)) = 1 Mbit/s`。

三角波半周期为 1000 ms。发送周期为 2 ms，所以每个上坡包含约 500 次更新。程序按照经过的毫秒计算命令值：

```
phase_ms = 0 ... 1000 ... 2000
current = 500 + 500 × phase_ms / 1000              (0 <= phase_ms <= 1000)
current = 500 + 500 × (2000 - phase_ms) / 1000   (1000 < phase_ms < 2000)
```

整数运算在波峰得到 1000，在每个波谷得到 500。`dji_motor_control()` 只在电机处于使能状态时调用该电流值，并由库按 `0x200` 帧和 `0x201` 的位置打包。

## 来源与范围

`E:/电控/DJI_motor/dji_motor.md` 是库的接口说明，上游 `dji_motor.c/.h` 中的注释说明了 DJI 电机 ID、反馈帧和四电机分组发送。适配遵循这些库行为。库里的 RT-Thread 定时器、PowerLimit 分支以及超电报文与本单电机 HAL 示例无关，没有接入。生成的 `f407  2.ioc` 仅声明了 MCU 和默认时钟，没有配置 CAN；本工程的 CAN GPIO、过滤器、中断和波特率都在 HAL 代码里设置，因此重新生成 CubeMX 代码会覆盖部分配置。

已在 CLion 的 OpenOCD/ST-LINK 配置基础上为该工程加入本地 CMake Flash 目标。实际烧录和电机旋转测试取决于目标板与 ST-LINK 连接，调试时通过电机实例确认速度反馈。
