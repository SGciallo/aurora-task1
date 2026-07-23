#!/usr/bin/env python3
"""摆动测试：让云台在 -60° 到 +60° 之间来回转"""
import serial
import struct
import time
import sys

HEAD = bytes([0x5A, 0xA5])
TAIL = bytes([0x7F, 0xFE])

def send(ser, yaw_deg):
    packet = HEAD
    packet += struct.pack('<B', 1)              # mode=1
    packet += struct.pack('<f', yaw_deg / 57.3) # deg -> rad
    packet += struct.pack('<f', 1.0)             # yaw_vel
    packet += struct.pack('<f', 0.0)             # yaw_acc
    packet += struct.pack('<f', 0.0)             # pitch = 0
    packet += struct.pack('<f', 0.0)             # pitch_vel
    packet += struct.pack('<f', 0.0)             # pitch_acc
    packet += TAIL
    ser.write(packet)

ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.05, rtscts=False, dsrdtr=False)
print("开始摆动测试...", flush=True)

print("[0] 归零...", flush=True)
for _ in range(30):
    send(ser, 0)
    time.sleep(0.03)

for round_num in range(3):
    print(f"=== 第 {round_num+1} 轮 ===", flush=True)
    
    print("[+] 右转 +60°...", flush=True)
    for _ in range(50):
        send(ser, 60)
        time.sleep(0.03)
    
    time.sleep(0.5)
    
    print("[-] 左转 -60°...", flush=True)
    for _ in range(50):
        send(ser, -60)
        time.sleep(0.03)
    
    time.sleep(0.5)

print("归零...", flush=True)
for _ in range(30):
    send(ser, 0)
    time.sleep(0.03)

ser.close()
print("测试完成", flush=True)
