# RR 机械臂

**郑州大学科协 · 璀璨实验室二轮考核项目**

一台在竖直平面内运动的二自由度机械臂。两段连杆由基座上的步进电机经同步带驱动，STM32 根据两臂的实测角度修正运动。腕端的三耳快换座可以安装丝杆柔性夹爪或定位笔，用同一台原型完成找点和轻质物品抓放。

<p align="center">
  <img src="assets/rr-arm/assembly-v2.png" height="320" alt="第二版 RR 机械臂 SolidWorks 总装，红色大臂和黄色小臂末端安装柔性夹爪">
  <img src="assets/rr-arm/arm-prototype.jpg" height="320" alt="RR 机械臂原型近照，可见白色两臂、同步带、腕端转接座和电控接线">
  <br><sub>左为第二版 SolidWorks 总装，右为机械臂原型的同步带、腕端与接线。</sub>
</p>

[机械与控制](#机械与控制) · [末端工具](#末端工具) · [实物演示](#实物演示) · [快速上手](#快速上手) · [考核任务](#考核任务) · [当前能力与后续](#当前能力与后续) · [考核现场与校园](#考核现场与校园)

## 机械与控制

- **双转动关节**。大臂中心距为 280 mm，小臂为 220 mm。两臂各采用 `14 齿 → 80 齿` 的减速方案，电机约转 5.7 圈，输出转 1 圈。小臂还有一级 `60 齿 → 60 齿` 的 1:1 同步传动，把放在基座上的电机动力送至肘关节。
- **臂角反馈**。两路 AS5600 直接测量两臂相对固定坐标系的角度。固件用实测角和目标角的误差调节步进方向与频率，并比较预计转量与实测转量以识别异常。
- **平面定位**。串口可给定绝对臂角或平面坐标。`GOTO` 用二连杆逆运动学计算目标，从几何可达范围、大臂限位和两臂差角等条件筛选目标姿态。坐标基准点是模型中小臂的末端，换工具后用各自的工具点偏置换算笔尖或夹持中心位置。
- **腕端姿态**。基座固定带轮经同步带将参考方向传到腕端，使末端在平面运动中保持名义安装方向。

```mermaid
flowchart LR
    PC["MobaXterm 串口终端"] <-->|"USART1"| MCU["STM32F103C8T6"]
    MCU -->|"STEP / DIR"| Arm["大臂与小臂步进驱动"]
    EncArm["两路 AS5600 臂角反馈"] -->|"I²C1 / I²C2"| MCU
    MCU -->|"STEP / DIR / nENBL"| DRV["夹爪 DRV8825"]
    DRV --> Claw["28 mm 步进电机与丝杆"]
    EncClaw["AS5047P 电机轴角反馈"] -->|"SPI2"| MCU
```

对应的工程入口在 [双臂控制与运动学](firmware/Core/Src/main.c)、[臂角读取](firmware/AS5600/AS5600.c) 和 [夹爪控制](firmware/ClawLib/src/motor_ctrl.c)。

## 末端工具

<p align="center">
  <img src="assets/rr-arm/gripper-prototype.jpg" height="270" alt="第二版丝杆柔性夹爪实拍，可见白色机架、铜螺母、连杆和黑色柔性夹指">
  <img src="assets/rr-arm/bayonet-lugs.jpg" height="270" alt="夹爪顶部的三耳快换公头实拍">
  <img src="assets/rr-arm/positioning-pen.jpg" height="270" alt="带快换公头的六角铅笔定位工具实拍">
  <br><sub>从左至右为丝杆柔性夹爪、三耳卡口公头、免螺丝定位笔。</sub>
</p>

### 丝杆柔性夹爪

28 mm 步进电机与 T4×1 丝杆通过联轴器直连，丝杆每转一圈给滑块约 1 mm 的理论轴向位移。分体滑块内包法兰铜螺母，经连杆带动两侧 TPU 夹指开合。夹持范围随接触高度和 TPU 的压缩而变化。

DRV8825 按 1/16 细分驱动步进电机。装在电机轴侧的 AS5047P 通过 SPI2 回传转子角度。合拢用一段时间内的低速判据停步并保持驱动使能，张开按记录的开口参考位置回程。夹稳与释放效果以实物观察为准。

<p align="center">
  <img src="assets/rr-arm/split-slider.png" width="450" alt="SolidWorks 中夹爪分体滑块的剖视结构，展示容纳法兰铜螺母的内腔">
  <br><sub>分体滑块与法兰螺母腔 · SolidWorks</sub>
</p>

### 三耳快换与定位笔

机械臂端安装通用母座，每件工具带一个同规格公头。对准插入口后沿轴向插入，再旋入卡槽至限位。圆柱止口用于对中，贴合端面建立轴向定位，卡耳负责扣住工具。第二版模型中，母座外径与公头盖均为 **Ø50 mm**，腕端转接座的圆台为 **Ø46 mm**。

定位笔用开槽夹持段卡入对边 7 mm 的六角铅笔。演示时可以先用笔尖找准目标点，换上夹爪后，再按夹持中心的工具偏置回到同一工件位置。夹爪线束随工具拆装。

## 实物演示

21 秒实拍记录了柔性夹爪接近桌面上的蓝色小件并抓取的过程。点击截帧或下方链接打开原视频。

<p align="center">
  <img src="assets/rr-arm/rr-arm-full-prototype.jpg" height="300" alt="装有柔性夹爪的 RR 机械臂整机实拍，可见同步带和底座电控">
  <a href="assets/rr-arm/light-object-demo.mp4">
    <img src="assets/rr-arm/light-object-demo-frame.jpg" height="300" alt="演示截帧，夹爪指尖夹住蓝色小件，点击打开视频">
  </a>
  <br><sub>左为装上柔性夹爪的整机实拍，右为轻件抓取演示截帧。</sub>
</p>

[打开轻件抓取演示（MP4，21 秒）](assets/rr-arm/light-object-demo.mp4)

## 快速上手

### 工程入口与环境

```text
firmware/        STM32 固件、Keil 工程与必要驱动库
mechanical/      SolidWorks 总装、零件及配合说明
docs/            项目需求、考核题面、Git 说明和设计报告
assets/rr-arm/   第二版 CAD 视图、原型照片和抓取演示
```

- **机械总装** 使用 SolidWorks 2024。打开 [机械臂与夹爪总装](mechanical/机械臂+夹爪/0机械臂_夹爪总装.SLDASM)，零件与子装配保留在 [机械基础任务目录](mechanical)。
- **主控固件** 使用 STM32F103C8T6、Keil μVision 5.39、Arm Compiler 5.06 Update 6（build 750）和 `STM32F1xx_DFP 2.4.1`。工程由 STM32CubeMX 6.18.1 生成初始化框架。入口为 [Keil 工程](firmware/MDK-ARM/1.uvprojx) 和 [CubeMX 配置](firmware/1.ioc)。

### 编译烧录与串口演示

1. 在 Keil 打开 `1.uvprojx`，安装对应芯片包和编译器，选择目标后执行 **Rebuild**。用 ST-LINK 通过 SWD 下载到 STM32。
2. 固定底座，检查电机驱动、编码器与供电接线，并给启动姿态留出运动空间。固件上电读取双臂角度后，会尝试设置程序定义的原位。
3. 串口终端设置为 **115200 bit/s、8 数据位、无校验、1 停止位、无流控**。PA9（TX）接 USB 转串口的 RX，PA10（RX）接其 TX，连接 GND。MobaXterm 中将命令逐条发送，以回车或换行提交。

### 串口指令

- `HOME` 回到程序定义的双臂原位。`GO θ1 θ2` 设置两臂绝对角，单位为度。`GOTO x y` 设置腕端坐标，单位为 mm。
- `STATUS` 查看实测臂角、目标角和电机指令速度。`STOP` 将双臂目标设为当下实测角。
- `CZERO` 在夹爪静止且未夹持时记录开口参考。`CLOSE` 合拢并保持，`OPEN` 回到记录的开口参考。

可以先用 `STATUS` 确认两臂都读到了角度，再做小角度 `GO` 验证运动方向。演示夹爪时，先把夹指置于预定开口并发 `CZERO`，再在实际可达的取件点和放件点演示轻件抓放。

## 考核任务

原题为《小型机器人机械系统设计与运动控制——竖直平面二自由度机械臂》。基础任务涵盖完整机构、双关节联合运动、串口交互、逆运动学与末端定位。进阶任务要求用装配模型、实际演示或测试数据验证。详见 [考核题目与验收要求](docs/assessment.md) 和 [考核原题 PDF](docs/assessment-brief.pdf)。

本项目的提交材料涉及以下题目。

- **机械进阶 1 和 6**　关节减速传动与间隙优化、远置驱动与运动部件减重。
- **机械进阶 2 和 3**　自主设计夹爪及传动机构、三耳快换末端接口与两种可互换工具。
- **控制进阶 1 和 3**　工作空间与目标姿态筛选、编码器计数和角度误差检测。

## 工程资料

- [项目需求](docs/requirements.md)、[Git 基础说明](docs/git-basics.md)和[考核原题](docs/assessment-brief.pdf)。
- 机械设计报告包括[关节减速传动](docs/reports/drive-and-backlash.docx)、[丝杆夹爪](docs/reports/gripper-drive.docx)、[三耳快换接口](docs/reports/quick-change-interface.docx)和[远置驱动减重](docs/reports/remote-drive.docx)。
- 控制设计报告包括[工作空间与限位](docs/reports/workspace-and-limits.docx)和[编码器与转角偏差检测](docs/reports/encoder-and-motion-error.docx)。
- [SolidWorks 装配说明](mechanical/说明.txt)记录了总装与实物之间的差异。

## 当前能力与后续

第二版是教学与演示原型，**目前只用于抓取轻质物品**。最终提交记录描述了较轻软物与硬物的夹持和提起。实际可用负载受持物姿态、步进电机余量、传动间隙及夹指变形影响。额定负载、持续运行和多次换装后的重复定位精度，需要按同一基准进一步测量。

三耳快换已经把机械臂和工具连接在统一的机械接口上。下一步可以做一套**舵机驱动夹爪**，使用同规格公头接入母座，另配所需供电与信号。复测新工具的质量、偏置、开合范围和抓取效果后，它就可以与丝杆夹爪和定位笔按任务互换。

总装与滑块视图、末端工具实拍取自第二版工程报告和 11 月 27 日的最终提交包。首页原型近照和演示视频来自团队后续实拍。

## 考核现场与校园

<p align="center">
  <img src="assets/rr-arm/lab-workshop.jpg" height="255" alt="郑州大学机院机器人步态训练实验室，两组在面试前调试的场地">
  <img src="assets/rr-arm/zzu-deep-blue-technology.jpg" height="255" alt="面试地点隔壁的郑州大学深蓝科技部">
  <br><sub>左为机院的机器人步态训练实验室。面试前，我们组和另一组在这里调试。右为面试地点隔壁的郑州大学深蓝科技部。</sub>
</p>

<p align="center">
  <img src="assets/rr-arm/zzu-mechanical-entrance.jpg" height="255" alt="郑州大学机院大门">
  <img src="assets/rr-arm/zzu-campus.jpg" height="255" alt="阳光穿过树梢的机院旁林荫路">
  <br><sub>左为机院大门，右为机院旁阳光斜照的林荫路。</sub>
</p>
