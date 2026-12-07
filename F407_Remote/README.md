# F407 高年级实践题与 DT7 遥控

工程运行在 RoboMaster C 型开发板 STM32F407IGH6，控制 CAN1 上 ID 为 1 的 C620/M3508。反馈解析、KEY 开环、速度 PI、串口与在线调参、位置闭环共用同一个固件。PI 从 HNU 的 `src/algorithm/pid/pid.c` 移植了位置式控制、梯形积分和限幅，速度环每 1 ms 执行一次。

## DT7 遥控接线与操作

1. 断电后用原装接收机线把 DR16 接到 C 板标有 `DBUS` 的那一列。C 板该列的 C8 是 DBUS 信号，B8 是 5 V，A8 是 GND。接线以外壳丝印和官方手册第 13 页为准。C620 继续接 CAN1，电调 ID 设为 1。
2. 打开已与 DR16 对频的 DT7。固定电机并确认急停有效，给 C 板和 C620 上电。从串口发 `GET`，确认 `READY=1` 和 `RC_ON=1`。也可以在 LinkScope 查看 `motion_ready` 和 `remote_online`。
3. 确认电机停稳，将右摇杆回中，左拨杆先拨到 **下档**，再拨到 **中档**。看到 `RC_ACTIVE=1` 后，推拉 **右摇杆上下轴** 控制正反转和速度，满行程对应输出轴 60 rpm。摇杆回中撤销电流，电机可自由滑停。
4. 左拨杆离开中档会退出遥控模式。连续 60 ms 未收到有效帧、DBUS 接收出错或电机反馈保护触发时也会撤销遥控输出。恢复后需要重新回中并完成下档到中档操作。

遥控使能期间，串口 `STOP` 仍可退出遥控并清零。其他串口运动指令返回 `ERROR`，KEY 的运动动作暂停。DBUS 接收用板载反相电路和 USART3 RX（PC11），100000 波特、8 位数据、偶校验、1 位停止位。帧解析参考 HNU 的 `src/modules/rc/dbus/rc_dbus.c`。

## CLion 构建和烧录

1. 用 CLion 打开本目录，选择 `cboard-debug` CMake 预设。
2. 选择构建目标 `flash` 并执行 **Build**。CMake 调用 OpenOCD 和 ST-Link，依次写入、校验、复位。成功时控制台显示 `Verified OK`。也可在已配置 CMake 的终端运行 `cmake --build --preset cboard-debug --target flash`。
3. 在 LinkScope 的调试器模式加载同次构建的 `cmake-build-cboard-debug/F407.elf`，选择 SWD，添加下表的符号。用于验收的 ELF 保留调试信息。构建还会生成 `F407.hex`。

本机预设使用已安装的 Arm GNU、CLion Ninja 和 OpenOCD。CMake 直接使用 `Core` 下的应用、C 板时钟和引脚配置。`F407.ioc` 是初始 CubeMX 模板，从中重新生成代码会覆盖当前时钟和 HAL 配置。

## 接线与操作

- C 板两针 CAN1 和 C620 的 CAN 口按 H 对 H、L 对 L 连接，双方共地。CAN 为 1 Mbps，C620 ID 设为 1。
- C 板外壳标 `UART2` 的四针口接 3.3 V USB 转 UART。按 C 板插座的 **1 RX、2 TX、3 GND、4 5V** 识别端子，适配器 TX 接 1、RX 接 2、GND 接 3，4 脚悬空。MCU 端是 USART1，PA9 为 TX，PB7 为 RX。
- 将串口助手设为 **115200、8N1、无流控**，以 ASCII 文本发送，每条命令附 LF 或 CRLF。固定电机并确认急停有效再发运动命令。
- C 板 `KEY` 位于 PA0，消抖 20 ms，依次触发正转、反转、停止。红色表示停，绿/蓝分别表示正/反。正、反各用约 1 A，最长 1 秒。换向前连续 100 ms 的转子转速绝对值须不超过 60 rpm，等 2 秒仍未停稳则停机。

| 串口命令 | 行为 |
|---|---|
| `SPD=80`、`SPD=-60` | 进入或更新速度闭环，输出轴目标范围 ±120 rpm |
| `TEST` | 依次运行 60、120、−60、0 rpm，每段 3 秒，然后退出测试模式 |
| `POS=90`、`POS=-180`、`POS=720` | 按相对初始零点的绝对多圈角度定位，输出轴速度限于 ±120 rpm |
| `GET` | 返回输出轴目标 rpm、生效的 Kp 和 Ki、模式、故障及 `READY` 和 `POS_VALID` |
| `STOP` | 清零电流、退出运动模式并取消同一批次的运动请求。超速或换向未停稳后，在反馈和转速恢复正常时可用它清除故障 |
| `ZERO` | 在停止且确认停稳后，用当前输出轴位置重新设定多圈零点 |

运动命令在执行时回复 `OK`，非法、越界或保护禁止的请求回复 `ERROR`。电流指令限幅为 ±16384（约 ±20 A），转子绝对转速达到 8000 rpm 或反馈中断 20 ms 时清零输出。上电时先等待反馈。电调晚上电或重新上电后，CAN 恢复、反馈连续稳定 50 ms 且无其他故障时显示 `READY=1`。电机保持停止，随后可直接发送新指令或重新按 KEY。断线前的运动模式和未执行的运动指令会被清除。

位置指令支持 ±36000°，位置零点默认取复位后首帧有效反馈。反馈间隔超过 2 ms、接收溢出或编码器增量刚好半圈时，位置标记失效。电调重新上线后，若要继续使用 `POS`，先将电机置于所需零点并停稳，发送 `ZERO`。新角度从该位置起算。保持 C620 的 1 kHz 反馈频率。

## LinkScope 变量

下面的变量都是带符号信息的 `volatile` 全局标量。

| 符号 | C 类型 | 单位或意义 |
|---|---|---|
| `rotor_encoder` | `uint16_t` | 转子单圈编码器计数 0～8191 |
| `rotor_speed_rpm` | `int16_t` | 转子 rpm |
| `torque_current_feedback` | `int16_t` | C620 转矩电流反馈原始刻度 |
| `motor_temperature_c` | `uint8_t` | °C |
| `motor_current_command` | `int16_t` | 已限幅的 C620 指令刻度 |
| `target_speed_rpm`、`output_speed_rpm` | `float` | 输出轴目标和实际 rpm |
| `target_angle_deg`、`output_angle_deg` | `float` | 输出轴目标和实际连续角度 ° |
| `speed_kp`、`speed_kp_active` | `float` | 比例系数，电流刻度/rpm |
| `speed_ki`、`speed_ki_active` | `float` | 积分系数，电流刻度/(rpm·s) |
| `gain_rejected`、`feedback_online`、`motion_ready`、`position_valid` | `uint8_t` | 1 分别表示系数越界、反馈在线、可接收运动指令、位置有效 |
| `motion_mode` | `uint8_t` | 0 停止、1 正转、2 反转、3 速度、4 TEST、5 位置、6 遥控 |
| `motion_fault` | `uint8_t` | 0 正常、1 反馈超时、2 超速、3 CAN、4 未停稳、5 初始化、6 位置失效 |
| `feedback_frame_count`、`uart_reply_drops` | `uint32_t` | 有效反馈累计数、串口应答队列溢出次数 |
| `can1_error_status` | `uint32_t` | CAN1 ESR 寄存器原始值 |
| `remote_online`、`remote_active` | `uint8_t` | 1 分别表示接收机在线、遥控已使能 |
| `remote_left_switch` | `uint8_t` | 左拨杆上、中、下分别为 1、3、2，0 表示离线 |
| `remote_right_vertical` | `int16_t` | 右摇杆上下轴去中心后的原始值 |

在 LinkScope 写入 `speed_kp` 和 `speed_ki`。初值为 55 和 300，接受范围分别为 0～200、0～2000，均可在 `Core/Inc/practice_settings.h` 按现场规定修改。超出范围或非数时，速度环继续使用上一次有效参数。同屏观察目标与实际速度或角度，速度的稳态误差、调节时间、超调量和位置保持误差以实机曲线验收。
