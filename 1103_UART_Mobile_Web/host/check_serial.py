#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
串口实时监视工具：验证开发板是否真的在往电脑发数据。
用法：py check_serial.py             (默认 COM4)
      py check_serial.py COM4
关闭上位机服务和串口助手后再运行本工具（串口只能被一个程序占用）。
看到连续输出 HELLO / ENV / ACK / TIME 行 = 固件正常发数据；
一行都没有 = 板子没发数据，检查是否下载了正确固件、程序是否运行。
按 Ctrl+C 退出。
"""
import sys
import time
import serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM4"

try:
    ser = serial.Serial(port, 115200, timeout=0.2)
except Exception as e:
    print(f"无法打开 {port}: {e}")
    print("请确认：1) 已插 USB 线  2) 串口助手/上位机已关闭  3) COM 号正确")
    sys.exit(1)

print(f"正在监听 {port} @115200 ...（按 Ctrl+C 退出）")
print("应看到类似：HELLO,STM32F407ZET6,LAB7 / ENV,1,23.5,60.0,OK / ACK,0 ...")
print("-" * 60)
count = 0
try:
    while True:
        if ser.in_waiting:
            raw = ser.readline()
            try:
                line = raw.decode("ascii", errors="ignore").strip("\r\n")
            except Exception:
                line = repr(raw)
            if line:
                print(line, flush=True)
                count += 1
        time.sleep(0.02)
except KeyboardInterrupt:
    print("-" * 60)
    print(f"共收到 {count} 行")
finally:
    ser.close()
