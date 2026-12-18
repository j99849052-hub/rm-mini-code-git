# RM Mini · 凌械战队电控

华南理工大学 · 2027 机甲杯机器人对抗赛

**[RM Mini 凌械战队电软方向报告（PDF）](RM%20Mini凌械战队电软方向报告.pdf)**

**[STM32F407VET6 整车工程](rm%20mini%20F407%20Main%20Plus%20Pro)** · [主程序](rm%20mini%20F407%20Main%20Plus%20Pro/Core/Src/main.c) · [CubeMX 配置](rm%20mini%20F407%20Main%20Plus%20Pro/rm%20mini%20F407%20Main%20Plus%20Pro.ioc) · [Keil 工程](rm%20mini%20F407%20Main%20Plus%20Pro/MDK-ARM/rm%20mini%20F407%20Main%20Plus%20Pro.uvprojx)

选麦轮主要是为了夹物块的时候方便微调。夹子跟物块差一点没对准，车直接往旁边挪一点就行。结果第一次把车放到地上试，前进后退都行，偏偏左右平移有问题。程序查了半天，最后把麦轮换了个位置就好了。报告里写了当时怎么发现装错的，仓库里也留了[改装前后的调试记录](机甲杯底盘_四轮闭环与遥控/README.md#排错记录)。

## 中期视频与对应工程

三个视频刚好用了三块板。视频在中期提交包里，下面按录视频时用的板子列出对应的 Keil 工程。

| 视频 | 主控 | Keil 工程 | 演示内容 |
| --- | --- | --- | --- |
| 底盘控制.mp4 | STM32F103C8T6 | [rm mini Motor Main](机甲杯底盘_四轮闭环与遥控/MDK-ARM/rm%20mini%20Motor%20Main.uvprojx) | 左摇杆控制前后和横移，右摇杆左右控制车头旋转 |
| 舵机角度控制（用夹爪演示）.mp4 | STM32F103ZET6 | [rm mini Servo](rm%20mini%20Servo/MDK-ARM/rm%20mini%20Servo.uvprojx) | SwB 控制升降，SwC 控制开合，拨回中档保持当前角度 |
| 串口和遥控器解码.mp4 | GD32F407VET6 | [rm mini GD32](rm%20mini%20GD32/MDK-ARM/rm%20mini%20GD32.uvprojx) | 接收 i-BUS 数据，解码后把六路通道值发给 VOFA+ |

串口视频里可以看第 27 秒到第 32 秒。左摇杆左右拨，第三列从 1000 左右变到 1998，松手又回到 1500 附近。这一列就是底盘程序里用来算横移速度的 CH4。[六列数据和摇杆、拨杆的对应关系](rm%20mini%20GD32/README.md)

## 主控更换与工程合并

底盘先在 F103 最小系统板上跑通，夹爪用正点原子精英板单独调。原来打算买块 STM32F407 天空星把两个工程合到一起，排针焊完、核心板换上去才发现买错了，手里这块是 **GD32F407VET6**。

为了赶中期，先用这块板过渡，找 Codex 帮忙把两个工程整体移植到 GD32。麦轮配速、四轮 PI 和夹爪调角度的逻辑沿用原来的写法，时钟、串口、定时器和引脚都重新配了。两个 GD32 工程还各自带了一份芯片库，所以那次 Git 提交里新增了很多文件。

- [rm mini GD32](rm%20mini%20GD32/README.md) 是录串口视频用的独立工程，只做解码和回传。
- [rm mini GD32 Main](rm%20mini%20GD32%20Main/MDK-ARM/rm%20mini%20GD32%20Main.uvprojx) 把底盘和夹爪合到了一起。[工程说明](rm%20mini%20GD32%20Main/README.md) 记录的是中期提交时的进度。之后在车上接回 M1 那组 3V3 和 GND，四个轮子都能正常转了。

### STM32F407VET6 整车工程

这次换回 STM32F407VET6，我重新分配了 F407 的 TIM 资源，把之前自己写的夹爪和底盘程序手动合并到了一起。

原来分开调的时候，底盘用 TIM3 的 PA6、PA7 读 M2 编码器，夹爪也用这两个脚控制舵机。两块板各用各的没问题，合到一块板上就冲突了。所以我把 TIM3 留给 M2，两个舵机改用 TIM9。

| 用途 | 定时器 | CH1 | CH2 |
| --- | --- | --- | --- |
| M1 编码器 | TIM4 | PD12 | PD13 |
| M2 编码器 | TIM3 | PA6 | PA7 |
| M3 编码器 | TIM8 | PC6 | PC7 |
| M4 编码器 | TIM1 | PE9 | PE11 |
| 夹爪舵机 PWM | TIM9 | PE5（升降） | PE6（开合） |

目前 STM32F407 版已编译通过，还没接线实测。等电硬组的核心板做好后会继续联调。

## 代码索引

- [M1 单轮测速](机甲杯底盘_M1速度闭环/README.md) 记录了试过的几种测速方式，以及最后为什么改用 STM32 直接读编码器。
- [四轮底盘主程序](机甲杯底盘_四轮闭环与遥控/Core/Src/main.c) 里搜 `mCountsPerWheel` 看测速，搜 `forwardWheelRpm` 看四轮配速，搜 `WheelPidUpdate` 看每个轮子的速度环。
- [夹爪主程序](rm%20mini%20Servo/Core/Src/main.c) 里搜 `lastServoUpdateTick` 看拨杆怎样逐步调角度，搜 `ServoSetAngle` 看角度怎样换算成 PWM 占空比。
- 提交 `3657b6a` 保留了移植前的 STM32 解码程序，可直接看[底盘接收回调](https://github.com/j99849052-hub/rm-mini-code-git/blob/3657b6accd4fdcbf7071b748c4e076d91e7225a5/机甲杯底盘_四轮闭环与遥控/Core/Src/main.c#L707)和[夹爪接收回调](https://github.com/j99849052-hub/rm-mini-code-git/blob/3657b6accd4fdcbf7071b748c4e076d91e7225a5/rm%20mini%20Servo/Core/Src/main.c#L344)。

## 编译环境

用 Keil µVision 5 打开对应目录下 `MDK-ARM` 里的 `.uvprojx`，编译器选 Arm Compiler 6.24。F103 工程用 Keil.STM32F1xx_DFP 2.4.1，STM32F407 工程用 Keil.STM32F4xx_DFP 3.1.1 和 STM32Cube FW_F4 V1.28.3，GD32 工程用 GigaDevice.GD32F4xx_DFP 3.0.3。烧录前请核对板上芯片型号。
