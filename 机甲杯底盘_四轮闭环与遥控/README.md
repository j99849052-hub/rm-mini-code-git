# 机甲杯底盘 四轮闭环与遥控

2026-11-30 台架开发版本。工程使用 STM32F103C8T6、CubeMX、Keil、亚博四路驱动板及 FS-i6S / FS-iA6B。

## 本版功能

- 四轮编码器由 STM32 的 TIM4、TIM3、TIM2、TIM1 直接读取，对应 M1 右后、M2 右前、M3 左后、M4 左前。按 2464 计数/圈换算转速，控制周期约 100 ms。
- 四轮分别保存速度环状态。代码保留 P、I、D 项，当前 Kd 为 0，实际使用 PI 闭环。STM32 经 USART2 发送四路 $pwm 驱动指令。
- USART3（PB11，115200 波特率）通过 ReceiveToIdle_IT 接收 i-BUS，检查帧长、帧头和校验和后解出 CH1–CH6。
- 左摇杆上下决定前后，左右决定横移。右摇杆左右决定车头旋转。三项叠加计算四轮目标，超过 LimitRpm 时统一按比例缩放，默认 80 RPM。
- FS-i6S 的 SwD 读取 CH6。收到有效帧且 CH6 在 900～1100 时允许驱动。拨下 SwD 后 CH6 约为 2000，STM32 清零四轮目标和 PID 状态，并立即经 USART2 发出四路零 PWM 指令。保持停车档时，四轮目标持续为零。
- 主循环检查 i-BUS 有效帧时间。上电默认停用，超过或等于 200 ms 未收到有效帧时进入同一停车流程。有效帧恢复且 SwD 位于未拨档时恢复使能，恢复前应先让摇杆回中。
- LimitOUT 默认 200，用于四轮 PID 的正负输出限幅和条件积分。LimitRpm 和 LimitOUT 集中定义在 main.c 的 PID 参数下方。

## 验收范围

- 已用 Keil Watch 验证摇杆通道、中位、方向和范围，并验证前后、横移、原地转向、组合动作和轮速限幅。
- STM32 断帧归零已通过台架模拟测试。无线停发测试中，接收机仍输出有效帧，实测通道回到设置的中位。
- 已在 Keil Watch 核对 SwD 两档的 CH6 值。SwD 实车停车、无线失联时 CH6 是否进入停车档，以及地面遥控行驶待验收。

## 打开工程

Keil 打开 [rm mini uart test.uvprojx](MDK-ARM/rm%20mini%20uart%20test.uvprojx)。工程使用 Arm Compiler 6.24 和 STM32F1xx_DFP 2.4.1。
