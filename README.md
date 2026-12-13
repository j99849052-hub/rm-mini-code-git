# RM Mini · 凌械战队电控

华南理工大学机甲杯机器人对抗赛。中期视频展示遥控器解码、四轮底盘和双舵机夹爪。三个演示工程分别对应三块开发板，另附一份在第三块板上集成底盘和夹爪的移植工程。

## 为什么这次改动较大

我们先用 STM32F103C8T6 跑通四轮底盘，再用正点原子精英板 STM32F103ZET6 单独调试夹爪。采购整车核心板时，我们以为买的是 STM32F407，没有核对完整型号。焊好排针、换上核心板后才发现买错了，手里的梁山派·天空星搭载的是 **GD32F407VET6**。

为赶上中期考核，我们决定暂时沿用这块板，请 Codex 协助将两个 F103 工程移植到 GD32。四轮速度闭环、麦轮解算、i-BUS 解码和舵机步进逻辑沿用原来的设计。换芯片后重新适配了启动文件、时钟、串口中断、定时器和引脚复用。原来两块板都用到了 PA6、PA7，合到一块板后需要重新分配资源。两个 GD32 工程各自附带厂商驱动和头文件，便于单独构建。相对 3657b6a，本次新增代码行中约 96% 位于两个 GD32 工程的 Drivers 目录。

**GD32 是过渡平台。** 等电硬组完成自研 STM32F407 核心板后，我们计划迁回 STM32，重新核对外设映射并做整车联调。

## 中期视频与工程

| 视频 | 主控 | Keil 工程 | 实测内容 |
| --- | --- | --- | --- |
| 底盘控制.mp4 | STM32F103C8T6 | [rm mini Motor Main](机甲杯底盘_四轮闭环与遥控/MDK-ARM/rm%20mini%20Motor%20Main.uvprojx) | 四轮调速、遥控行驶和转向 |
| 舵机角度控制（用夹爪演示）.mp4 | STM32F103ZET6 | [rm mini Servo](rm%20mini%20Servo/MDK-ARM/rm%20mini%20Servo.uvprojx) | 用 SwB、SwC 控制夹爪升降和开合 |
| 串口和遥控器解码.mp4 | GD32F407VET6 | [rm mini GD32](rm%20mini%20GD32/README.md) | 解码 i-BUS，向 VOFA+ 回传六路数据 |

[rm mini GD32 Main 整车移植工程](rm%20mini%20GD32%20Main/README.md) 将底盘与夹爪合到同一块天空星上。目前已做编译和电脑端回归测试，尚未实车联调。串口视频使用上表的独立演示工程。两段机构视频在移植前拍摄。

## 从哪里看代码

- [四轮闭环与遥控](机甲杯底盘_四轮闭环与遥控/README.md) 保留麦轮安装纠正、供电排查和参数调整记录。
- [夹爪主程序](rm%20mini%20Servo/Core/Src/main.c) 用 20 ms 时间间隔逐步更新两个目标角度，拨杆回中时保持目标。
- [早期底盘解码](https://github.com/j99849052-hub/rm-mini-code-git/blob/3657b6accd4fdcbf7071b748c4e076d91e7225a5/机甲杯底盘_四轮闭环与遥控/Core/Src/main.c#L707) 和 [早期夹爪解码](https://github.com/j99849052-hub/rm-mini-code-git/blob/3657b6accd4fdcbf7071b748c4e076d91e7225a5/rm%20mini%20Servo/Core/Src/main.c#L344) 固定到提交 `3657b6a`，可对照移植前的 STM32 接收回调。
- [M1 单轮速度闭环](机甲杯底盘_M1速度闭环/README.md) 保留早期单轮调试基线。

## 编译

使用 Keil µVision 5 和 Arm Compiler 6.24。STM32 工程使用 Keil.STM32F1xx_DFP 2.4.1，GD32 工程使用 GigaDevice.GD32F4xx_DFP 3.0.3。进入对应目录的 `MDK-ARM`，打开同名 `.uvprojx` 即可编译。各工程按表中芯片配置，烧录前请核对目标板。
