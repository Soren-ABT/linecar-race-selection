# 电赛电控小车

| 要做的事 | 工程入口 | 输出 |
| --- | --- | --- |
| 用 MSPM0G3507SPTR 参赛 | [CCS 工程](MSPM0G3507/LineCarG3507.projectspec) 或 [TI 构建脚本](MSPM0G3507/build.ps1) | `MSPM0G3507/build/LineCarG3507.hex` |
| 用 STM32F103C8 练习 | [Keil 工程](STM32F103/LineCar.uvprojx)，十路选 `LineCar10` | `STM32F103/Objects10/LineCar10.hex` |
| 在电脑上跑同一份控制器 | [模拟器](sim/run.ps1) | 每个反馈方式的完赛数和用时 |

两个主控各有自己的工程目录，共用 [控制源码](shared)。接线、供电、霍尔方向和普通循迹的历史数据见[接线与既有测试](接线与既有测试.md)。H 题使用左右两个驱动轮、一个被动万向轮和十路灰度。准备实车时需确认两路霍尔的 A、B 信号及灰度板输出方式。

移到 E 盘后的资料中，底板 STEP 可用于核对安装位置，MPU6050 寄存器手册可用于核对器件识别、量程和采样设置。[底板 3.2.3 模型](<E:/电赛/培训资料/电赛小车底板3.2.3.STEP>) · [MPU6050 寄存器手册](<E:/电赛/电控学习资料/STM32入门教程资料/模块资料/模块资料/13-MPU6050 陀螺仪加速度计/RM-MPU-6000A.pdf>)

## V009 固件选择

双霍尔加 MPU6050 的四圈竞速版，在 128 辆未参与调参的模拟车中完成 107 次，81 次进入 35 秒，中位用时 34.10 秒。另取 64 辆车各跑五次，252/320 次完赛，184/320 次进入 35 秒，33/64 辆连续五次全部完赛。[赛道、计时对照和物理扰动](results/V009-赛道评估.md) · [四圈轨迹与累计完赛率](results/V009-h4-assessment.png)

| 配置 | MSPM0G3507 参赛工程 | STM32F103 十路练习工程 |
| --- | --- | --- |
| 650‰，以连续完赛为先 | [TI 稳速 HEX](MSPM0G3507/build/LineCarG3507.hex) | [STM32 稳速 HEX](STM32F103/Objects10/LineCar10.hex) |
| 1000‰，加 MPU 竞速，掉线后自动收速 | [TI 竞速 HEX](MSPM0G3507/build/Race1000/LineCarG3507Race1000.hex) | [STM32 竞速 HEX](STM32F103/Objects10/Race1000/LineCar10Race1000.hex) |
| 1000‰，已标定的纯霍尔小车冲击 35 秒 | [TI 纯霍尔竞速 HEX](MSPM0G3507/build/HallSprint/LineCarG3507HallSprint.hex) | [STM32 纯霍尔竞速 HEX](STM32F103/Objects10/HallSprint/LineCar10HallSprint.hex) |

仅有霍尔时，主版在第二组 128 辆车中完成 100 次，中位 41.06 秒。纯霍尔竞速版完成 66 次，中位 32.98 秒，其中 63 次在 35 秒内。两个主控均使用同一份控制源码和相同的物理单位。需要重建纯霍尔竞速版时，在工程根目录执行 `python tools/build_hall_sprint.py`。它在临时副本中编译，并将验证后的固件写入各主控的 `HallSprint` 子目录。[竞速选型与码包校验](profiles/HallSprint/selection.json)

## V008 固件和五次复跑

两个主控各有 H 题 650‰ 与 1000‰ 两套镜像。Keil 工程可选 `LineCar10` 或 `LineCar10Race1000`，TI 与 Keil 脚本均支持 `-RacePwmLimit 1000`。竞速镜像在输出目录的 `Race1000` 子目录中。`python tools/verify_firmware.py` 对照 ELF 检查全部五个 HEX、初始栈地址与中断向量。

无标线段用连续两帧首次见线的位置修正下一圈同方向的接入偏差，并将一部分修正用于镜像方向。半圆段按约一拍的行程补偿光学采样延迟。固件将 21 种可能姿态下的探头几何计算改为定点，并利用协方差传播的稀疏结构。1200 组随机协方差与双精度独立计算逐元素对照，最大误差为 3.59×10⁻⁹。

在 TI 的实际编译产物上回放同一圈 1273 帧输入，V007 导航函数最多执行 330926 条 Thumb 指令，V008 为 127137 条。回放涵盖两段无标线行驶与两段半圆。实板整周期峰值和超期次数可从串口的 `loop_peak_us` 与 `missed_ticks` 读取。

严格示例外形占地 242×148 mm，轮距 132 mm。56 辆模拟车各重复五次起跑，每辆车的质量、质心、轮胎、电机和六段标定固定，起跑摆位、电压、传感延迟和局部滑区按趟变化。纯霍尔在 650‰ 完赛 242/280 次，29/56 辆五次全过。带陀螺仪在 1000‰ 完赛 184/280 次，25/56 辆五次全过，100/280 次在 35 秒内有效完赛，最好 32.14 秒。[稳速复跑](results/V008-repeat650.json) · [竞速复跑](results/V008-repeat1000.json)

模拟器的 `-DetectorLeadMm` 和 `-DetectorPitchMm` 分别接受实际前伸和探头间距。固件用 `CAR_SENSOR_LEAD_MM` 和 `CAR_SENSOR_PITCH_MM` 声明已知尺寸。

## 跑 2024 H 题

上电待机后，将左右驱动轮的轴中点放在 A，按下表摆正车头并通过串口选题。发送 `run` 或按启停键出发，`stop` 停车，`route line` 返回连续黑线练习。左右电机和编码器前进方向须先校准。两块十路主控都以 PA0 高电平提示经过顶点，可接带限流的 LED 和适配 3.3 V 逻辑输入的有源蜂鸣器驱动。电池低压报警器独立监测电池。

| 串口指令 | 起点朝向 | 路线和终点 |
| --- | --- | --- |
| `route h1` | 朝 B | 从 A 直行到 B，提示并停车 |
| `route h2` | 朝 B | A→B→C→D→A，沿两段半圆行驶，回到 A 停车 |
| `route h3` | 朝 C | A→C→B→D→A，过两次对角线，回到 A 停车 |
| `route h4` | 朝 C | 将 H3 路线连续跑四圈，回到 A 停车 |

在本目录执行：

```powershell
& ./MSPM0G3507/build.ps1
& ./STM32F103/build.ps1
& ./sim/run.ps1 -Route H4 -Pace 100 -FirstSeed 150 -Trials 24 -Detail
```

## 版本和成绩

| 版本 | 内容 | 实验 |
| --- | --- | --- |
| V000 | [迁移时的混合工程和原始目录依赖](versions/V000-迁移原版.zip) | 保留原始文件及原有固件 |
| V001 | [分别可编译的两套工程](versions/V001-baseline.zip)，保留迁移时的控制算法 | [H4 开发组 24 次](results/V001-h4-dev.csv)；双霍尔 11 次完赛，加 MPU6050 为 17 次，6 秒断开 MPU 为 12 次 |
| V002 | [圆弧观测与轮式里程计联合校准](versions/V002-arc-ekf.zip)，带 7 状态扩展卡尔曼滤波 | [同一批 24 次](results/V002-h4-dev.csv)依次完成 21、24、24 次。[另一批 40 次](results/V002-h4-dev360.csv)依次完成 36、39、39 次 |
| V003 | [白地观测、轮速前馈与真实印刷赛道](versions/V003-optical-capture.zip) | H4 两组纯霍尔完成 [23/24](results/V003-h4-dev.csv)、[39/40](results/V003-h4-dev360.csv)。连续七条练习路线的纯霍尔从 73/84 提至 [80/84](results/V003-line-dev.csv) |
| V004 | [万向轮动力学、交叉线和高速规划](versions/V004-field-dynamics.zip) | [四圈含扰动逐车记录](results/V004-h4-field-pwm650-150-n24/outcomes.csv)，[公开赛道两倍图](results/V004-line-reference-pwm650-450-n24-uk-2024-x2/summary.csv) |
| V005 | [四项赛题独立选路、提示和停车](versions/V005-four-tasks.zip) | 650‰ 场地扰动组中，双霍尔加 MPU6050 的 24 辆车全部完成[第一项](results/V005-h1-field-pwm650-150-n24/summary.csv)和[第二项](results/V005-h2-field-pwm650-150-n24/summary.csv)。有效用时中位数分别为 3.53 s 和 11.95 s。纯霍尔分别完成 22 次和 17 次 |
| V006 | [可测量的左右轮里程标定](versions/V006-measured-odometry.zip) | 650‰、纯霍尔四圈在两批场地扰动车辆上分别由 12/24 提至 [21/24](results/V006-h4-field-pwm650-150-n24-bench/summary.csv)，由 14/40 提至 [33/40](results/V006-h4-field-pwm650-360-n40-bench/summary.csv)。第二批 1000‰ 由 13/40 提至 [27/40](results/V006-h4-field-pwm1000-360-n40-bench/summary.csv) |
| V007 | [对角线平滑入弯、可测量的三轮外形](versions/V007-entry-and-outline.zip) | 96 辆独立混排的扰动模拟车，经过六段标定，650‰ 四圈完赛数为 [纯霍尔 92、加陀螺仪 93、陀螺仪掉线 89](results/V007-h4-field-pwm650-1000-n96-bench-mixed/summary.csv)。1000‰ 分别为 [59、90、65](results/V007-h4-field-pwm1000-1000-n96-bench-mixed/summary.csv) |
| V008 | [实时导航与双平台两档固件](versions/V008-real-time-navigation.zip) | [五次复跑的竞速结果](results/V008-repeat1000.json) |
| V009 | [双平台固件、模拟器、研究数据和源码](versions/V009-race-selection.zip) | [独立车辆验证与重复性](results/V009-赛道评估.md) · [全部候选版本与记录](results/V009-candidates.zip) |

## 用实车霍尔计数标定

准备时让装好电池和轮子的整车做两段直行、两段左弯和两段右弯。每段保存开始与结束时串口 `e` 显示的左右 `CNT` 差值。沿事先量好的直线或圆弧测驱动轴中点实际行过的长度，记录车身起止方向的变化，向右为正。也可用俯视录像跟踪轴中点，累加路径长度，再从车身两个标记量出航向变化。原地转动、量弯道起终点的直线距离、或直接用编码器反推外部长度都会影响拟合。

CSV 表头用 `left_ticks,right_ticks,arc_mm,yaw_deg`。多台车可另加 `vehicle` 列。运行下列命令后，将第一条命令的输出中以 `odom` 开头的三个整数发给对应车辆。左右轮换向或传动比改变后应重新测量。默认编译配置为轮径 65 mm、轮距 145 mm、每轮转一圈 1320 个四倍频计数，实车传动不同时需同时修改固件配置和拟合脚本的命令行参数。

```powershell
python tools/fit_odometry.py measurements.csv
& ./sim/run.ps1 -Route H4 -Environment Field -FirstSeed 150 -Trials 1 -Feedback halls -BenchCalibration -CalibrationLog measurements.csv
```

串口 `odom` 查询当前值，`odom clear` 清除标定。待机时可以写入，重新上电后需要重发。程序会在每次 H 题出发时加载该组距离比例、转向比例和每米航向偏差，比赛中继续用本车灰度与可选陀螺仪修正。

仿真对每台车先做六段独立练习。模拟量尺在场外每 50 ms 观察一次轴中点，加入读点和量角误差。用于拟合的数据只有行程、转角和两路整数霍尔计数。六段练习共 16.2 s，比赛单独从 A 静止重新计时。首批 24 辆的四圈结果中，650‰ 加 MPU6050 的完赛数由 19 降至 16，下一批 40 辆在两种条件下均为 26。可用逐车记录区分陀螺仪与车轮标定的作用。[原始标定读数](results/V006-h4-field-pwm650-360-n40-bench/measurements.csv) · [无标定的同一批底盘](results/V006-h4-field-pwm650-360-n40/summary.csv)

V001 起的版本包内含逐文件 SHA-256 清单。用 `python tools/snapshot.py --verify 版本文件路径` 检查完整性。仿真裁判按题目检查顶点顺序、圆弧覆盖、声光位置及指定终点的停车。成绩来自动力学仿真。赛题第四项按赛区排名计分，西安电子科技大学的总结报告列出陕西赛区最快 24 秒，另一队开源项目报告 35 秒。[原题](https://res.nuedc-training.com.cn/topic/2024/topic_116.html) · [赛题解析和陕西赛区结果](https://res.eeyxs.com/21dianyuan/nuedc/202410/20241009092953S1GDHZ.pdf) · [开源队伍项目](https://github.com/abcuer/2024-NUEDC-H-TI_CAR)

V002 的固件从左右编码器和可选陀螺仪预测位置。在黑线上用光电阵列观测圆弧半径和弧端位置，修正航向、编码器尺度和传感器前伸距离。进入无标线对角线后仅依赖车载测量。默认 PWM 上限为 650‰，首组纯霍尔和带陀螺仪的成功圈组用时中位数分别为 50.67 秒、49.33 秒。第二组参与选型，两个开发组都没有实车测量值。

## 2024 H 题实车器件

配套“10路灰度循迹模块”资料中的 `pro_1.ioc` 指定 STM32F030C8T6，固件 `Core/Src/main.c` 在该芯片上采集 ADC 并输出黑白状态。若照片中的灰度板为这款，适合练习；按 2024 H 题赛后解析的单 MCU 要求，参赛配置应采用无辅助 MCU 的光电对管和比较器，输出十路兼容 3.3 V 的电平接到主控，或改为由 MSPM0 直接采样。现有十路固件读取数字输入。整车含传感器的轮廓需实量，题目上限为 25 × 15 × 15 cm。[赛后解析的传感器说明与测评条款](https://res.eeyxs.com/21dianyuan/nuedc/202410/20241009092953S1GDHZ.pdf#page=11)

## 逐车回放和开放赛道

V003 在入弯前保留 21 种起始角度与里程尺度的组合。若某一组合预计探头已压到黑线，实测仍全白，该组合的权重就会下降。第二批 40 辆模拟车中，纯霍尔、加陀螺仪和第 6 秒断开陀螺仪三种配置各有 39 次完赛，成功用时中位数分别为 49.59、49.30、49.50 秒。连续七条赛道的第二组 168 次测试中，纯霍尔完成 155 次，带陀螺仪完成 156 次。实车串口的 `loop_peak_us` 记录控制中断耗时峰值，`missed_ticks` 记录下一周期开始时上次控制尚未返回的次数；100 Hz 的周期为 10,000 微秒。

```powershell
& ./sim/run.ps1 -Route H4 -FirstSeed 173 -Trials 1 -Feedback halls -TraceFile trajectory.csv -Detail
& ./sim/run.ps1 -Route Line -Course uk-2024 -PrintScale 2 -FirstSeed 300 -Trials 16
```

第一条命令按 10 ms 记录一次真值、固件自身的估计、实际看到的灰度位图、两轮目标及 PWM。第二条命令使用放大两倍的 UKMARS 2024 印刷图，`-PrintScale 1` 使用其原尺寸。打印图标、交叉点及弯道标记都能影响模拟探头。[赛道、尺寸与复现方法](sim/data/ukmars/README.md)

## 底盘尺寸与场地扰动

底盘按左右两个有刷电机驱动、两个正交霍尔编码器测速、第三个轮子自由随动建模。每 1 ms 计算三个接触点的载荷、轮胎抓地、轮轴转动和车体运动，每 10 ms 执行一次固件控制。参考组已抽样质量 0.65–1.50 kg、横向质心偏差 ±12 mm、重心高度 30–75 mm、路面摩擦系数 0.45–0.95，局部低附着带仅保留原摩擦的 20%–45%。每辆车的纵向质心位于驱动轴到后万向轮距离的 18%–38%。这些范围是试验假设。

`-Environment Field` 增加左右轮半径差、万向轮拖距和转轴阻尼、光电排安装偏角、0–20 ms 灰度延迟、0–10 ms 编码器延迟、偶发灰度误码、陀螺仪比例及温漂、负载导致的电池压降，以及地面固定位置的一块额外低附着区。连续练习赛道上的污迹、断线与交叉标记都按地面坐标采样，同一台模拟车在不同控制方案下使用同一组扰动。

提供的底板 3.2.3 STEP 单实体外包尺寸约 176.59 × 100.00 × 35.07 mm，体积 107.43 cm³。均匀材料时，底板质心在 CAD 坐标 (0.08, −4.14, 22.44) mm。装上电机、电池、轮子和探头后，整车质量、质心和外廓仍须实测。默认裁判沿用 220 × 150 mm 的矩形整车轮廓。V007 支持按部件实测投影计分。[CAD 原始计算](results/V004-plate-geometry.json)

```powershell
& ./sim/run.ps1 -Route H4 -Environment Field -FirstSeed 150 -Trials 24 -Detail
& ./sim/run.ps1 -Route H4 -RacePwmLimit 1000 -FirstSeed 360 -Trials 40
& ./sim/run.ps1 -Route Line -Course uk-2024 -PrintScale 2 -Environment Field -FirstSeed 450 -Trials 24
```

V004 保留了 650‰ 的板载默认上限。把 H 题 PWM 上限编译为 800‰ 及以上会启用按剩余距离制动、横向加速度限速和在线估计电机可达转速的速度规划。1000‰ 参考组四圈中，带 MPU6050 的 40 辆模拟车有 39 辆完成，完赛中位数 33.93 s，27 辆在 35 s 内有效完赛。纯霍尔有 29 辆完成。开启全部场地扰动后，另一批 24 辆模拟车在同样 1000‰ 下分别完成 17 次和 11 次。每项成功时间仅统计通过全部点位、圆弧、声光信号和终点停车判定的运行。[40 辆参考结果](results/V004-h4-reference-pwm1000-360-n40/summary.csv) · [24 辆扰动结果](results/V004-h4-field-pwm1000-150-n24/summary.csv)

## 三轮整车实测与裁判复现

量左右驱动轮接地中心的间距，以两点中点为原点，前方为正 x，右方为正 y。投影 CSV 每行填写一个由实际材料覆盖的矩形，单位 mm。可用多个矩形拼出轮胎、传感器排和异形底板。裁判在车体坐标内检查每个顶点是否落在任一部件上，并沿黑弧依次检查投影与漆线的相交情况。高度须另行实测。若轮距为 145 mm，题面 150 mm 宽度只剩 5 mm 给两侧外伸量之和；应量左右轮胎外缘后再确定参赛配置。

[示例整车](sim/data/outlines/three-wheel-example.csv) 的投影为 242 × 148 mm，驱动轮距假设为 132 mm。按相同轨迹使用两种裁判，650‰、带 MPU6050 时，[实心外接矩形](results/V007-Envelope-h4-field-pwm650-1000-n48-bench-mixed/summary.csv) 有 47/48 次有效完赛，[按部件投影](results/V007-Union-h4-field-pwm650-1000-n48-bench-mixed/summary.csv) 有 29/48 次。两份文件用于演示判定差异，替换为自己的实测投影后才能推断实车。

```powershell
& ./sim/run.ps1 -Route H4 -Population Mixed -Environment Field -FirstSeed 1000 -Trials 48 -BenchCalibration -TrackMm 132 -Outline sim/data/outlines/three-wheel-example.csv
python tools/measure_chassis.py scales.csv --track-mm 132 --caster-x-mm -135 --caster-y-mm 0
```

称量时装好电池、电机和传感器，把三个轮子的接触点分别放在同一平面内的三只秤上。应在各个倾角分别去皮，使三秤都测量垂直于该平面的反力。CSV 表头为 `tilt_axis,angle_deg,left_g,right_g,caster_g`，质量读数用克。平面行写 `flat,0`。整个平台前端抬高用 `x` 和正角度，右侧抬高用 `y` 和正角度，反向取负。车轮在接触面处止动，电池和活动件固定在原位，万向轮保持同一方向。只有水平读数时可以得到总质量及平面质心。加入不同倾角后，脚本由压力中心位移联合求出质心高度，并给出各次读数的残差。

摩擦试验使用同种轮胎与同块地面，可在轮胎锁止、无附加竖直分力时实测水平拉力和该胎法向载荷。每种表面单独记录 `normal_n,pull_n`，用 `--friction pull.csv` 拟合通过原点的力比。起滑峰值与持续滑动拉力应分别拟合。模型用一个综合摩擦圆近似纵横附着，实测得到的纵向力比可作为初始参数。将实测值填入 `-MassKg -CgXmm -CgYmm -CgHeightMm -GripMu`。球形随动轮用 `-Caster Ball`，带偏置转叉的万向轮用 `-Caster Swivel`。轮胎半径、空载轮速和减速箱输出端堵转转矩也可单独设置。
