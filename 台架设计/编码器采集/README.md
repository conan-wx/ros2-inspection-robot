# 手推轮编码器采集

只读轮子，不接收速度指令；GP2～GP5 始终为低。用于以后支起底盘、断开电机电源时，用手转轮检查接线方向和每转计数。不是 ROS 电机驱动。在桌面先运行：

```bash
python3 台架设计/编码器采集/验证计数.py
```

实物装配后可用 Raspberry Pi Pico（RP2040，非无线版）的 [MicroPython 固件](https://micropython.org/download/RPI_PICO/) 和 USB CDC；下载时记录版本与 UF2 的 SHA-256。先断开两个电机的红、黑粗线，再接 USB。用 mpremote 从本目录复制 `encoder.py`、`main.py` 到空白测试板；复制前备份旧程序。复位后采集输出格式：

```text
t_ms,left_x4,right_x4,left_invalid,right_invalid
```

主循环每 100 ms 输出一次累积整数；毫秒计数会回绕。一次跳过两个正交状态记一次 invalid、不猜方向。慢速手转一整圈设为正方向时应接近 +1920 计数；反转应相反。两侧安装方向相反，先记录实际符号。出现非法跳变先查接地、5 V 转 3.3 V 芯片、线束和边沿质量。零非法跳变不能证明没有漏掉一整组周期；高速测量须更换硬件捕获并对比外部参考。程序做过桌面解码测试，未刷板。
