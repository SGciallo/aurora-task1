#!/usr/bin/env python3
"""串口直发测试：手动构造 VisionToGimbal 数据包发送给小云台"""
import serial
import struct
import time

# 构造数据包 (29字节, 5A A5 头, 7F FE 尾)
head = bytes([0x5A, 0xA5])
mode = 1  # AUTO_AIM
yaw = 0.785   # 45度 rad
yaw_vel = 1.0
yaw_acc = 0.0
pitch = 0.35  # 20度 rad
pitch_vel = 1.0
pitch_acc = 0.0
tail = bytes([0x7F, 0xFE])

packet = head + struct.pack('<B', mode)  # mode
packet += struct.pack('<f', yaw)          # yaw (float, little-endian)
packet += struct.pack('<f', yaw_vel)
packet += struct.pack('<f', yaw_acc)
packet += struct.pack('<f', pitch)
packet += struct.pack('<f', pitch_vel)
packet += struct.pack('<f', pitch_acc)
packet += tail

print(f"Packet ({len(packet)} bytes): {packet.hex(' ').upper()}")
print(f"  yaw  = {struct.unpack('<f', packet[3:7])[0]:.4f} rad = {struct.unpack('<f', packet[3:7])[0]*57.3:.1f} deg")
print(f"  pitch= {struct.unpack('<f', packet[15:19])[0]:.4f} rad = {struct.unpack('<f', packet[15:19])[0]*57.3:.1f} deg")

try:
    ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.05)
    print(f"Opened {ser.port} at {ser.baudrate} baud")
    
    for i in range(100):
        ser.write(packet)
        print(f"[{i:3d}] Sent {len(packet)} bytes", end='')
        
        # Read response
        try:
            data = ser.read(43)
            if len(data) >= 43:
                if data[0] == 0x5A and data[1] == 0xA5:
                    mode_rx = data[2]
                    yaw_rx = struct.unpack('<f', data[3:7])[0]
                    pitch_rx = struct.unpack('<f', data[15:19])[0]
                    print(f" | mode={mode_rx} yaw={yaw_rx*57.3:.1f}deg pitch={pitch_rx*57.3:.1f}deg")
                else:
                    print(f" | RX: {data[:10].hex(' ')}... (bad header)")
            else:
                print(f" | RX: {len(data)} bytes (too short)")
        except Exception as e:
            print(f" | RX error: {e}")
        
        time.sleep(0.03)
        
except Exception as e:
    print(f"Error: {e}")
finally:
    if 'ser' in locals() and ser.is_open:
        ser.close()
        print("Serial closed.")
