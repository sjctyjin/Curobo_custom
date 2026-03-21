#!/usr/bin/env python3
"""
================================================================================
Fanuc SQL Interface
================================================================================
從 teleop_collector.py 提取的獨立模組
用於透過 SQL Server 與 Fanuc 機器人通訊
"""

import time
import struct
import numpy as np
from typing import Tuple

# SQL 連線
try:
    import pymssql
    HAS_PYMSSQL = True
except ImportError:
    HAS_PYMSSQL = False
    print("⚠️ pymssql 未安裝: pip install pymssql")

# 串口通訊 (夾爪)
try:
    import serial
    HAS_SERIAL = True
except ImportError:
    HAS_SERIAL = False
    print("⚠️ pyserial 未安裝: pip install pyserial")


class FanucSQLInterface:
    """
    透過 SQL Server 與 Fanuc 機器人通訊
    """

    def __init__(
            self,
            server: str = '127.0.0.1', # Default to localhost for safety
            user: str = 'sa',
            password: str = 'pass',
            database: str = 'Fanuc',
            gripper_port: str = 'COM5'
    ):
        self.server = server
        self.user = user
        self.password = password
        self.database = database
        self.gripper_port = gripper_port

        self.conn = None
        self.cursor = None
        self.ser = None

        # 當前機器人狀態
        self.current_joints_deg = np.zeros(6)  # J1-J6 (度)
        self.current_pose = np.zeros(6)  # X, Y, Z, W, P, R
        self.current_gripper = 0.0  # 夾爪位置 (mm)
        self.gripper_torque = 0

        # 目標位置 (用於遙操作)
        self.target_pose = np.zeros(6)  # X, Y, Z, W, P, R
        self.target_gripper_cmd = 1  # 1=開, 0=關

        # 連線
        self._connect()

    def _connect(self):
        """建立連線"""
        # SQL 連線
        if HAS_PYMSSQL:
            try:
                self.conn = pymssql.connect(
                    server=self.server,
                    user=self.user,
                    password=self.password,
                    database=self.database
                )
                self.cursor = self.conn.cursor()
                print(f"✅ SQL Server 連線成功: {self.server}")
            except Exception as e:
                print(f"❌ SQL Server 連線失敗: {e}")

        # 串口連線 (夾爪)
        if HAS_SERIAL:
            try:
                self.ser = serial.Serial(
                    port=self.gripper_port,
                    baudrate=115200,
                    parity='E',
                    stopbits=serial.STOPBITS_ONE,
                    bytesize=serial.EIGHTBITS,
                    timeout=0.1
                )

                print(f"✅ 夾爪串口連線成功: {self.gripper_port}")
            except Exception as e:
                print(f"❌ 夾爪串口連線失敗: {e}")
                self.ser = None

    def read_robot_state(self) -> Tuple[np.ndarray, np.ndarray, float, str]:
        """
        從 SQL 讀取機器人當前狀態

        Returns:
            joints_rad: 6個關節角度 (弧度)
            pose: [X, Y, Z, W, P, R]
            gripper: 夾爪位置
            timestamp: 時間戳
        """
        if not self.cursor:
            return np.zeros(6), np.zeros(6), 0.0, "No Connection"

        try:
            self.cursor.execute("""
                SELECT [X], [Y], [Z], [W], [P], [R], 
                       [J1], [J2], [J3], [J4], [J5], [J6], [time]
                FROM [Coord_Status]
            """)
            row = self.cursor.fetchone()
            
            timestamp = "N/A"
            
            if row:
                # 解包前 12 個數值
                vals = row[:12]
                # 第 13 個是時間
                if len(row) > 12:
                    timestamp = str(row[12])

                # 檢查空值
                if any(v is None or str(v).strip() == '' for v in vals):
                    # print("有空值")
                    return np.radians(self.current_joints_deg), self.current_pose, self.current_gripper, timestamp

                x, y, z, w, p, r, j1, j2, j3, j4, j5, j6 = vals

                # 更新位姿
                self.current_pose = np.array([
                    float(x), float(y), float(z),
                    float(w), float(p), float(r)
                ])

                # 更新關節 (度)
                self.current_joints_deg = np.array([
                    float(j1), float(j2), float(j3),
                    float(j4), float(j5), float(j6)
                ])

                # 初始化目標位置
                if np.all(self.target_pose == 0):
                    self.target_pose = self.current_pose.copy()
            
            # 讀取夾爪狀態
            self._read_gripper_state()

            # 轉換為弧度
            joints_rad = np.radians(self.current_joints_deg)

            return joints_rad, self.current_pose, self.current_gripper, timestamp

        except Exception as e:
            # print(f"❌ 讀取 SQL 失敗: {e}")
            return np.zeros(6), np.zeros(6), 0.0, "Error"

    def _read_gripper_state(self):
        """讀取夾爪狀態"""
        if not self.ser:
            return

        try:
            self.ser.read_all()  # 清空緩衝區
            # 發送讀取命令
            self.ser.write(bytes([0x01, 0x04, 0x00, 0x26, 0x00, 0x05, 0xd1, 0xc2]))
            received_data = self.ser.read(200)

            if len(received_data) >= 13:
                self.gripper_torque = struct.unpack('>H', received_data[3:5])[0]
                self.current_gripper = struct.unpack('>H', received_data[7:9])[0] / 1000.0
        except Exception as e:
            pass  # 靜默處理錯誤

    def send_target_pose(self, pose: np.ndarray, move_type: str = 'linear'):
        """
        發送目標位姿到 SQL (讓機器人移動)

        Args:
            pose: [X, Y, Z, W, P, R] - 位置(mm) 和姿態(度)
            move_type: 'linear' 或 'joint'
        """
        if not self.cursor:
            return

        try:
            current_time = time.strftime('%Y-%m-%d %H:%M:%S')

            sql_query = f"""
                UPDATE PR_Status SET 
                    X_J1 = '{pose[0]:.2f}',
                    Y_J2 = '{pose[1]:.2f}',
                    Z_J3 = '{pose[2]:.2f}',
                    W_J4 = '{pose[3]:.2f}',
                    P_J5 = '{pose[4]:.2f}',
                    R_J6 = '{pose[5]:.2f}',
                    move = '1',
                    moveType = 'coord',
                    time = '{current_time}'
                WHERE PR_No = 'PR[3]'
            """

            self.cursor.execute(sql_query)
            self.conn.commit()

        except Exception as e:
            print(f"❌ 發送目標位姿失敗: {e}")

    def send_joint_positions(self, joint_angles_deg: np.ndarray, pr_number: str = 'PR[4]'):
        """
        發送關節角到 Fanuc (用於 IK 控制，避免奇異點)
        
        Args:
            joint_angles_deg: 6個關節角度（度）[J1, J2, J3, J4, J5, J6]
            pr_number: PR 編號，預設為 'PR[4]'
        """
        if not self.cursor:
            return

        try:
            current_time = time.strftime('%Y-%m-%d %H:%M:%S')

            sql_query = f"""
                UPDATE PR_Status SET 
                    X_J1 = '{joint_angles_deg[0]:.2f}',
                    Y_J2 = '{joint_angles_deg[1]:.2f}',
                    Z_J3 = '{joint_angles_deg[2]:.2f}',
                    W_J4 = '{joint_angles_deg[3]:.2f}',
                    P_J5 = '{joint_angles_deg[4]:.2f}',
                    R_J6 = '{joint_angles_deg[5]:.2f}',
                    move = '1',
                    moveType = 'joint',
                    time = '{current_time}'
                WHERE PR_No = '{pr_number}'
            """

            self.cursor.execute(sql_query)
            self.conn.commit()

        except Exception as e:
            print(f"❌ 發送關節角失敗: {e}")

    def send_gripper_command(self, open_gripper: bool):
        """
        控制夾爪開關

        Args:
            open_gripper: True=開啟, False=關閉
        """
        if not self.ser:
            return

        try:
            if open_gripper:
                # 開啟夾爪
                self.ser.write(bytes([0x01, 0x06, 0x00, 0x10, 0x00, 0x90, 0x88, 0x63]))
                try:
                    current_time = time.strftime('%Y-%m-%d %H:%M:%S')
                    sql_query = f" UPDATE PR_Status SET  [ON_GRAP] = '0',time = '{current_time}' WHERE PR_No = 'PR[3]'"
                    self.cursor.execute(sql_query)
                    self.conn.commit()
                except Exception as e:
                    print(f"❌ 發送目標位姿失敗: {e}")
            else:
                # 關閉夾爪
                self.ser.write(bytes([0x01, 0x06, 0x00, 0x10, 0x00, 0x91, 0x49, 0xA3]))

                try:
                    current_time = time.strftime('%Y-%m-%d %H:%M:%S')
                    sql_query = f" UPDATE PR_Status SET  [ON_GRAP] = '1',time = '{current_time}' WHERE PR_No = 'PR[3]'"
                    self.cursor.execute(sql_query)
                    self.conn.commit()
                except Exception as e:
                    print(f"❌ 發送目標位姿失敗: {e}")
            self.ser.read(200)
        except Exception as e:
            print(f"❌ 夾爪控制失敗: {e}")

    def close(self):
        """關閉連線"""
        if self.cursor:
            self.cursor.close()
        if self.conn:
            self.conn.close()
        if self.ser:
            self.ser.close()
