import serial
import time
import struct
import platform

class GripperController:
    def __init__(self, port="COM5", baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.is_connected = False

    def connect(self):
        """連接夾爪"""
        try:
            self.ser = serial.Serial(
                self.port,
                self.baudrate,
                parity='E',
                stopbits=serial.STOPBITS_ONE,
                bytesize=serial.EIGHTBITS,
                timeout=0.1
            )
            self.is_connected = True
            print(f"✅ Gripper connected on {self.port}")
            time.sleep(1)  # 等待連接穩定
            return True
        except Exception as e:
            print(f"❌ Gripper connection failed: {e}")
            self.is_connected = False
            return False

    def close(self):
        """關閉連接"""
        if self.ser and self.ser.is_open:
            self.ser.close()
            self.is_connected = False
            print("Displayed gripper disconnected")

    def _send_command(self, data):
        """發送指令"""
        if not self.is_connected:
            return False
        try:
            self.ser.write(bytes(data))
            return True
        except Exception as e:
            print(f"❌ Gripper send command failed: {e}")
            return False

    def grasp(self):
        """閉合夾爪 (抓取)"""
        print("🔒 Gripper closing...")
        # 0x01, 0x06, 0x00, 0x10, 0x00, 0x91, 0x49, 0xA3 (From user script)
        cmd = [0x01, 0x06, 0x00, 0x10, 0x00, 0x91, 0x49, 0xA3]
        return self._send_command(cmd)

    def release(self):
        """開啟夾爪 (釋放)"""
        print("🔓 Gripper opening...")
        # 0x01, 0x06, 0x00, 0x10, 0x00, 0x90, 0x88, 0x63 (From user script)
        cmd = [0x01, 0x06, 0x00, 0x10, 0x00, 0x90, 0x88, 0x63]
        return self._send_command(cmd)

    def get_status(self):
        """
        讀取夾爪狀態
        Return: (position, is_success)
        position: 0 (Open) ~ 1000 (Closed)
        is_success: True if something is grasped (10 < pos < 900)
        """
        if not self.is_connected:
            return None, False

        try:
            # 清空緩衝區
            self.ser.read_all()
            
            # 發送讀取指令
            # 0x01, 0x04, 0x00, 0x26, 0x00, 0x05, 0xd1, 0xc2 (From user script)
            cmd = [0x01, 0x04, 0x00, 0x26, 0x00, 0x05, 0xd1, 0xc2]
            self.ser.write(bytes(cmd))
            time.sleep(0.1)  # 給一點時間回應
            
            # 接收數據 (User script reads 200 bytes)
            received_data = self.ser.read(200)
            
            if len(received_data) < 13: # 至少要有足夠的字節來解析到 temperature
                 print(f"⚠️ Gripper read incomplete data: {len(received_data)} bytes")
                 return None, False

            # 解析數據 (From user script)
            # torque = struct.unpack('>H',received_data[3:5])[0]
            # speed = struct.unpack('>H',received_data[5:7])[0]
            position = struct.unpack('>H',received_data[7:9])[0]
            # voltage = struct.unpack('>H',received_data[9:11])[0]
            # temperature = struct.unpack('>H',received_data[11:13])[0]
            
            print(f"📝 Gripper Position: {position}")
            
            # 判斷抓取是否成功
            # 根據實際測試數據:
            # - Position 63, 133 = 抓空 (夾爪幾乎完全閉合)
            # - Position ≈ 800 = 抓到橙色球 (有東西撐住)
            # 修正: position > 150 表示有東西撐住夾爪
            # 失敗: position <= 150 (夾爪接近完全閉合 = 抓空)
            # 成功: position > 150 (有東西撐住夾爪)
            is_success = False
            if position > 400 and position < 850:
                is_success = True
            else:
                print(f"   ⚠️ 判定為抓空 (閾值: pos > 150) 值 : {position}")
            
            return position, is_success
            
        except Exception as e:
            print(f"❌ Gripper get status failed: {e}")
            return None, False

if __name__ == "__main__":
    # Test
    gripper = GripperController()
    if gripper.connect():
        gripper.grasp()
        time.sleep(2)
        pos, success = gripper.get_status()
        print(f"Position: {pos}, Success: {success}")
        gripper.release()
        gripper.close()
