# TC264D 灰度循迹小车

灰度传感器测量黑线偏差，转向外环按偏差产生左右差速指令，两侧速度 PI 结合编码器反馈驱动电机。另有 IMU 定角转向和 VOFA 调试模式。

~~~text
灰度测量 → 循迹偏差 → 转向 PD → 左右目标轮速 → 两路速度 PI → PWM
                                              ↑
                                         编码器反馈
~~~

| 入口 | 功能 |
| --- | --- |
| [cpu0_main.c](user/cpu0_main.c) | 外设初始化与主任务 |
| [gray_sensor.c](code/gray_sensor.c) · [track.c](code/track.c) | 灰度采样与偏差传递 |
| [contro.c](code/contro.c) · [pid.c](code/pid.c) | 转向、速度闭环和前馈 |
| [imu660.c](code/imu660.c) · [vofa.c](code/vofa.c) | 姿态数据与上位机调试 |

当前快照保留环岛、斑马线识别的待实现项。用 AURIX Development Studio 导入根目录的 ADS 工程。比赛经历与代码归属见[项目分工说明](TEAM.md)，合并源码包见 [Releases](https://github.com/glb66615/21-SmartCar/releases)。
