# 项目分工说明

这个工程用于展示 TC264D 灰度循迹、差速控制和嵌入式调试。源码可以核对灰度采样、轮速反馈、转向 PD 和双轮速度 PI 的实现。

郭林波参加四川省机器人循迹竞赛，获省级三等奖。该仓库没有公布成员名单、个人模块归属及正式参赛版本对应关系，因此仅列出可以核对的技术模块。

| 模块 | 源码 |
| --- | --- |
| 灰度采样与偏差 | [gray_sensor.c](code/gray_sensor.c) · [track.c](code/track.c) |
| 转向与轮速闭环 | [contro.c](code/contro.c) · [pid.c](code/pid.c) |
| IMU 与调参 | [imu660.c](code/imu660.c) · [vofa.c](code/vofa.c) |
