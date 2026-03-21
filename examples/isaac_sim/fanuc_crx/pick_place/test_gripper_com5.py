#!/usr/bin/env python3
"""
COM5 夾爪測試程式
測試：1秒合閉 -> 1秒開啟 -> 循環

Usage:
python test_gripper_com5.py
"""

import serial
import time
import struct

COM_PORT = "COM5"
BAUD_RATE = 115200

def main():
    print(f"嘗試連接 {COM_PORT}...")
    
    try:
        ser = serial.Serial(COM_PORT, BAUD_RATE, parity='E',
                    stopbits=serial.STOPBITS_ONE,
                    bytesize=serial.EIGHTBITS,
                    timeout=0.1)
        print(f"✅ 已連接 {COM_PORT} (波特率: {BAUD_RATE})")
        time.sleep(1)  # 等待連接穩定
        
        # 測試循環
        for i in range(3):
            print(f"\n=== 測試 {i+1}/3 ===")
            
            # 合閉 (發送 0)
            print("🔒 夾緊 (發送 '0')...")
            ser.write(bytes([0x01, 0x06, 0x00, 0x10, 0x00, 0x91, 0x49, 0xA3]))

            time.sleep(1)
            received_data = ser.readline()
            ser.write(bytes([0x01, 0x04, 0x00, 0x26, 0x00, 0x05, 0xd1, 0xc2]))  # Start Read
            
            # 接收數據 Num1
            received_data = ser.read(200)
            # data = ser.read(200)
            print(received_data)

            torque = struct.unpack('>H',received_data[3:5])
            speed = struct.unpack('>H',received_data[5:7])
            position = struct.unpack('>H',received_data[7:9])
            voltage = struct.unpack('>H',received_data[9:11])
            temperature = struct.unpack('>H',received_data[11:13])
            #
            print("扭力值 : ",torque)
            print("速度 : ",speed)
            print("位置 : ",position)
            print("電壓 : ",voltage)
            print("溫度 : ",temperature)
            time.sleep(5)
            
            # 開啟 (發送 1)
            print("🔓 放開 (發送 '1')...")
            ser.write(bytes([0x01, 0x06, 0x00, 0x10, 0x00, 0x90, 0x88, 0x63]))
            time.sleep(1)
            received_data = ser.readline()
            ser.write(bytes([0x01, 0x04, 0x00, 0x26, 0x00, 0x05, 0xd1, 0xc2]))  # Start Read
            
            # 接收數據 Num1
            received_data = ser.read(200)
            # data = ser.read(200)
            print(received_data)

            torque = struct.unpack('>H',received_data[3:5])
            speed = struct.unpack('>H',received_data[5:7])
            position = struct.unpack('>H',received_data[7:9])
            voltage = struct.unpack('>H',received_data[9:11])
            temperature = struct.unpack('>H',received_data[11:13])
            #
            print("扭力值 : ",torque)
            print("速度 : ",speed)
            print("位置 : ",position)
            print("電壓 : ",voltage)
            print("溫度 : ",temperature)
            time.sleep(1)
        
        print("\n✅ 測試完成")
        ser.close()
        
    except serial.SerialException as e:
        print(f"❌ 串口錯誤: {e}")
    except Exception as e:
        print(f"❌ 錯誤: {e}")

if __name__ == "__main__":
    main()
