#!/usr/bin/env python3
"""串口 CBoard 格式测试 (FF 头, 0D 尾, 28字节)"""
import serial
import struct
import time

# CBoard 格式: FF | mode | yaw | yaw_vel | yaw_acc | pitch | pitch_vel | pitch_acc | crc8 | 0D
packet = bytes([0xFF])                      # head
packet += struct.pack('<B', 1)              # mode=1
packet += struct.pack('<f', 0.785)          # yaw=45deg
packet += struct.pack('<f', 1.0)            # yaw_vel
packet += struct.pack('<f', 0.0)            # yaw_acc
packet += struct.pack('<f', 0.35)           # pitch=20deg
packet += struct.pack('<f', 1.0)            # pitch_vel
packet += struct.pack('<f', 0.0)            # pitch_acc
packet += bytes([0x00])                     # crc8
packet += bytes([0x0D])                     # tail

print(f"CBoard Packet ({len(packet)} bytes): {packet.hex(' ').upper()}")

try:
    ser = serial.Serial('/dev/ttyUSB1', 115200, timeout=0.05)
    print(f"Opened {ser.port}")
    for i in range(50):
        ser.write(packet)
        if i % 10 == 0:
            print(f"[{i:3d}] Sent CBoard {len(packet)} bytes")
        time.sleep(0.03)
    ser.close()
    print("Done. Check if gimbal moved!")
except Exception as e:
    print(f"Error: {e}")
