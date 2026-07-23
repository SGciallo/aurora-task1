#!/usr/bin/env python3
"""带帧同步的串口测试"""
import serial
import struct
import time

HEAD = bytes([0x5A, 0xA5])
TAIL = bytes([0x7F, 0xFE])

def build_packet(mode, yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc):
    return HEAD + struct.pack('<B', mode) + \
           struct.pack('<f', yaw) + struct.pack('<f', yaw_vel) + struct.pack('<f', yaw_acc) + \
           struct.pack('<f', pitch) + struct.pack('<f', pitch_vel) + struct.pack('<f', pitch_acc) + \
           TAIL

def find_header(data, start=0):
    """在数据中找 5A A5 头的位置"""
    for i in range(start, len(data) - 28):
        if data[i] == 0x5A and data[i+1] == 0xA5:
            if i + 29 <= len(data):
                if data[i+27] == 0x7F and data[i+28] == 0xFE:
                    return i
    return -1

def parse_packet(data, offset):
    mode = data[offset+2]
    yaw = struct.unpack('<f', data[offset+3:offset+7])[0]
    yaw_vel = struct.unpack('<f', data[offset+7:offset+11])[0]
    pitch = struct.unpack('<f', data[offset+15:offset+19])[0]
    return mode, yaw, yaw_vel, pitch

packet = build_packet(1, 0.785, 1.0, 0.0, 0.35, 1.0, 0.0)
print(f"Packet ({len(packet)} bytes): {packet.hex(' ').upper()}")

ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)
print(f"Opened {ser.port} at {ser.baudrate} baud")

buf = b''
for i in range(100):
    ser.write(packet)
    
    # 读入缓冲区
    try:
        buf += ser.read(200)
    except:
        pass
    
    # 尝试找完整帧
    idx = find_header(buf)
    if idx >= 0:
        mode, yaw, yaw_vel, pitch = parse_packet(buf, idx)
        print(f"[{i:3d}] mode={mode} yaw={yaw*57.3:.1f}deg pitch={pitch*57.3:.1f}deg yaw_vel={yaw_vel:.2f}")
        buf = buf[idx+29:]  # 消费掉
    else:
        if buf:
            print(f"[{i:3d}] no frame found, buf={len(buf)} bytes: {buf[:15].hex(' ')}")
    
    time.sleep(0.03)

ser.close()
print("Done.")
