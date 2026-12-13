# rm mini GD32 Main 整车工程

适用立创天空星 GD32F407VET6，Keil MDK 5、Arm Compiler 6.24、GD32F4xx_DFP 3.0.3。打开 `MDK-ARM/rm mini GD32 Main.uvprojx`。保留 16 MHz 内部时钟，APB1 和 APB2 均不分频。修改系统时钟时须同时复核串口、定时器时钟和舵机预分频。

本工程从 `rm mini Motor Main` 和 `rm mini Servo` 的磁盘版本迁移，接收部分沿用 `rm mini GD32` 的 PB11 实测方案。原工程独立保留。整车版在电脑上验证，尚未烧录或带载运行。

## 当前阶段与信号分配

目前保留接收机单测接线即可。电机 12 V 和舵机外接 5 V 保持断开。下表是程序分配，不代表已经接线。改接时先断开电池、降压模块、USB 和调试器供电。信号从旧主控拔下后再接新板，不要让两个主控同时驱动一条信号线。两块板的电源输出不并联。舵机使用独立稳压电源并与主控共地。

|信号|原 STM32 端|天空星 GD32 端|GD32 外设|
|---|---|---|---|
|iA6B 的 i-BUS SERVO 信号|PB11|PB11，现有接线不变|USART2 RX，AF7|
|驱动板 RX|PA2|PA2|USART1 TX，AF7，115200 8N1|
|M1 右后编码器 A、B|PB6、PB7|PB6、PB7|TIMER3 CH0、CH1，AF2|
|M2 右前编码器 A、B|PA6、PA7|PA6、PA7|TIMER2 CH0、CH1，AF2|
|M3 左后编码器 A、B|PA0、PA1|PC6、PC7|TIMER7 CH0、CH1，AF3|
|M4 左前编码器 A、B|PA8、PA9|PE9、PE11|TIMER0 CH0、CH1，AF1|
|舵机 1 升降信号|精英板 PA6|PE5|TIMER8 CH0，AF3|
|舵机 2 开合信号|精英板 PA7|PE6|TIMER8 CH1，AF3|

旧线按上表原引脚的先后顺序平移，A、B 不调换。若没有确认旧线顺序，先对照实物标记。驱动板只收指令，PA3 不使用，驱动板 TX 不用接。不要同时使用电脑 USB 直控驱动板和 PA2 控制。SWD 保留 PA13、PA14，PA0 留给板载按键。先核实驱动板和编码器信号电平、共地及端子方向，再安排上电。

引脚复用参考 [GD32F407xx 数据手册](https://www.gd32mcu.com/data/documents/datasheet/GD32F407xx_Datasheet_Rev2.7.pdf#page=62) 和 [天空星板载按键](https://openkits-wiki.easyeda.com/zh-hans/tkx/tkx-gd32f407vet6/beginner/key-principle.html)。

## 控制与调试

- `Core/Src/board.c` 负责串口、时基、四个正交编码器、两路舵机输出和 PB2 心跳。主循环只读同一帧的通道快照。后续换 STM32 时主要替换此文件、启动文件、时钟和芯片库。
- `Core/Src/ibus.c` 校验 32 字节 i-BUS 帧并提取前 10 个通道。CH1 旋转、CH3 前后、CH4 横移、CH6 SwD、CH7 SwB、CH8 SwC。
- `Core/Src/control.c` 负责运动学、测速、PID、拨杆逻辑和指令格式。四轮每 100 ms 按实际间隔更新，2464 计数/圈，M3、M4 计数取反。按原顺序先归一化，再应用 ±20 死区。转速上限 300 rpm，控制输出限幅 ±1800，Kp、Ki、Kd 分别为 1、0.7、0。保留原参数不等于已经核实驱动板的最大允许值。
- 启动先发四路零指令。上电或断帧恢复后须先识别 SwD 停车档（约 2000），再在三个运动轴均回中时切至使能档（约 1000）。未回中切换会被拒绝，需要重新经过停车档。退出使能立即清零并发送停车指令，无需等待下一次测速。
- SwD 只管理底盘。首次识别 SwB、SwC 同时居中才输出两个 90° 目标（7.5% 占空比）。SwB 上抬下落，SwC 上夹下开。两路每 20 ms 步进 0.6°，50° 到 130°，中档保持。完成机械安装后要重新确认实际方向和限位。新工程只启用已测试的两个舵机。
- 连续 200 ms 无有效帧时，底盘清零，舵机保持已有占空比并停止步进。恢复后两拨杆需重新回中。接收机可能在无线失联后继续输出有效帧，因此此检查只覆盖串口断帧。无线失联时 CH6 是否回停车档、CH7 和 CH8 是否回中仍须实测。调试器暂停时软件无法继续发送停车指令。
- Watch 1 查看 `ibusValidFrames`、`frameFresh`、`StopImmediatestate`（1 表示底盘使能）、`servoReady`、两个角度、三个拨杆和 `motorTxErrors`。后者只计发送超时，不能证明驱动板收到了命令。Watch 2 展开 `wheels[0]` 到 `wheels[3]`，依次是 M1 到 M4。每轮包含 encoderCount、deltaCount、rpm、targetRpm、error、out。另有 pidConfig、LimitRpm、LimitOUT。
- 首次验收顺序为断动力观察 Watch、核对四路计数与正负方向、测两路占空比、单独验证各执行器、最后联调。未验证正负方向前不要闭环带动力运行。

## 电脑端回归测试

在工程根目录用 MinGW GCC 运行。此测试不访问硬件。

```powershell
gcc -std=c11 -Wall -Wextra -Werror -O2 -ICore/Inc Core/Src/ibus.c Core/Src/control.c Tests/control_test.c -o control_test.exe
.\control_test.exe
```
