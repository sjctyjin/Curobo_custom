#!/usr/bin/env python3
"""
================================================================================
Fanuc CRX20ial + 夾爪 資料收集腳本 (SQL 通訊 + 鍵盤遙操作)
================================================================================
"""

import json
import os
import sys
import time
import math
import struct
import threading
from pathlib import Path
from datetime import datetime
from typing import Optional, Tuple
import numpy as np
import pandas as pd
import pyarrow as pa
import pyarrow.parquet as pq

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

# 鍵盤監聽
try:
    from pynput import keyboard
    HAS_PYNPUT = True
except ImportError:
    HAS_PYNPUT = False
    print("⚠️ pynput 未安裝: pip install pynput")

# OpenCV (錄影)
try:
    import cv2
    HAS_OPENCV = True
except ImportError:
    HAS_OPENCV = False
    print("⚠️ opencv 未安裝: pip install opencv-python")


class FanucSQLInterface:
    """
    透過 SQL Server 與 Fanuc 機器人通訊
    """

    def __init__(
            self,
            server: str = '127.0.0.1',
            user: str = 'sa',
            password: str = 'pass',
            database: str = 'Fanuc',
            gripper_port: str = 'COM3'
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


class KeyboardTeleop:
    """
    鍵盤遙操作控制器

    控制映射:
        W/S - X+ / X-
        A/D - Y+ / Y-
        Q/E - Z+ / Z-
        R/T - W+ / W- (Roll)
        F/G - P+ / P- (Pitch)
        C/V - R+ / R- (Yaw)
        O/P - 夾爪開/關
        SPACE - 暫停/繼續錄製
        ENTER - 結束當前 episode
        ESC - 退出程式
    """

    def __init__(
            self,
            pos_step: float = 20.0,  # 位置步進 (mm)
            rot_step: float = 2.0,  # 姿態步進 (度)
    ):
        self.pos_step = pos_step
        self.rot_step = rot_step

        # 控制狀態
        self.delta_pose = np.zeros(6)  # [dx, dy, dz, dw, dp, dr]
        self.gripper_cmd = None  # None=不變, True=開, False=關

        # 錄製控制
        self.is_recording = False
        self.end_episode = False
        self.exit_program = False

        # 按鍵狀態
        self.pressed_keys = set()

        # 啟動鍵盤監聽
        if HAS_PYNPUT:
            self.listener = keyboard.Listener(
                on_press=self._on_press,
                on_release=self._on_release
            )
            self.listener.start()

    def _on_press(self, key):
        """按鍵按下事件"""
        try:
            k = key.char.lower() if hasattr(key, 'char') else key
        except:
            k = key

        self.pressed_keys.add(k)

        # 夾爪控制 (單次觸發)
        if k == 'o':
            self.gripper_cmd = True  # 開啟
            print("🔓 夾爪: 開啟")
        elif k == 'p':
            self.gripper_cmd = False  # 關閉
            print("🔒 夾爪: 關閉")

        # 錄製控制
        if key == keyboard.Key.space:
            self.is_recording = not self.is_recording
            status = "▶️ 開始錄製" if self.is_recording else "⏸️ 暫停錄製"
            print(status)

        if key == keyboard.Key.enter:
            self.end_episode = True
            self.is_recording = False
            print("⏹️ 結束 Episode")

        if key == keyboard.Key.esc:
            self.exit_program = True
            print("🚪 退出程式...")

    def _on_release(self, key):
        """按鍵釋放事件"""
        try:
            k = key.char.lower() if hasattr(key, 'char') else key
        except:
            k = key

        self.pressed_keys.discard(k)

    def get_delta_pose(self) -> np.ndarray:
        """
        根據當前按下的按鍵計算位姿增量

        Returns:
            delta: [dx, dy, dz, dw, dp, dr]
        """
        delta = np.zeros(6)
        if self.is_recording:
            # 位置控制
            if 'w' in self.pressed_keys:
                delta[0] += self.pos_step  # X+
            if 's' in self.pressed_keys:
                delta[0] -= self.pos_step  # X-
            if 'a' in self.pressed_keys:
                delta[1] += self.pos_step  # Y+
            if 'd' in self.pressed_keys:
                delta[1] -= self.pos_step  # Y-
            if 'q' in self.pressed_keys:
                delta[2] += self.pos_step  # Z+
            if 'e' in self.pressed_keys:
                delta[2] -= self.pos_step  # Z-

            # 姿態控制
            if 'r' in self.pressed_keys:
                delta[3] += self.rot_step  # W+ (Roll)
            if 't' in self.pressed_keys:
                delta[3] -= self.rot_step  # W-
            if 'f' in self.pressed_keys:
                delta[4] += self.rot_step  # P+ (Pitch)
            if 'g' in self.pressed_keys:
                delta[4] -= self.rot_step  # P-
            if 'c' in self.pressed_keys:
                delta[5] += self.rot_step  # R+ (Yaw)
            if 'v' in self.pressed_keys:
                delta[5] -= self.rot_step  # R-

            return delta
        else:
            print("請先按空白鍵進入錄影功能")

    def get_gripper_command(self) -> Optional[bool]:
        """獲取夾爪指令並清除"""
        cmd = self.gripper_cmd
        self.gripper_cmd = None
        return cmd

    def reset_episode_flag(self):
        """重置 episode 結束標誌"""
        self.end_episode = False

    def stop(self):
        """停止鍵盤監聽"""
        if hasattr(self, 'listener'):
            self.listener.stop()


class FanucGR00TDataCollector:
    """
    Fanuc CRX20ial GR00T 資料收集器
    整合 SQL 通訊、鍵盤遙操作、影片錄製
    """

    def __init__(
            self,
            dataset_path: str,
            fps: int = 10,
            camera_id: int = 0,
            camera_key: str = "ego_view",
            video_width: int = 640,
            video_height: int = 480,
            # SQL 設定
            sql_server: str = '127.0.0.1',
            sql_user: str = 'sa',
            sql_password: str = 'pass',
            sql_database: str = 'Fanuc',
            # 夾爪設定
            gripper_port: str = 'COM7',
            # 遙操作設定
            pos_step: float = 5.0,
            rot_step: float = 2.0,
    ):
        self.dataset_path = Path(dataset_path)
        self.fps = fps
        self.camera_id = camera_id
        self.camera_key = camera_key
        self.video_width = video_width
        self.video_height = video_height

        # 建立目錄
        self._create_directories()

        # 初始化機器人介面
        self.robot = FanucSQLInterface(
            server=sql_server,
            user=sql_user,
            password=sql_password,
            database=sql_database,
            gripper_port=gripper_port
        )

        # 初始化鍵盤控制
        self.teleop = KeyboardTeleop(
            pos_step=pos_step,
            rot_step=rot_step
        )

        # 資料集統計
        self.episode_count = 0
        self.total_frames = 0
        self.episodes_info = []
        self.tasks_info = []

        # 當前 episode 暫存
        self._current_data = None
        self._video_writer = None
        self._cap = None

        # 夾爪狀態 (正規化 0-1)
        self._gripper_open = True

    def _create_directories(self):
        """建立目錄結構"""
        (self.dataset_path / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)
        (self.dataset_path / "meta").mkdir(parents=True, exist_ok=True)
        (self.dataset_path / "videos" / "chunk-000" / f"observation.images.{self.camera_key}").mkdir(
            parents=True, exist_ok=True
        )

    def _normalize_gripper(self, gripper_mm: float) -> float:
        """
        正規化夾爪值到 0-1
        根據你的夾爪行程調整
        """
        # 假設夾爪行程 0-85mm
        max_opening = 85.0
        return np.clip(gripper_mm / max_opening, 0.0, 1.0)

    def start_episode(self, task_description):
        """開始新的 Episode"""
        print(f"🎬 初始化 Episode {self.episode_count + 1}...")
        self._current_data = {
            "task_description": task_description,
            "states": [],
            "actions": [], 
            "timestamps": [],
            "start_time": time.time()
        }
        
        # 初始化影片錄製
        video_dir = self.dataset_path / "videos" / "chunk-000" / f"observation.images.{self.camera_key}"
        video_path = video_dir / f"episode_{self.episode_count:06d}.mp4"
        
        # 使用 OpenCV 錄製
        import cv2
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        self._video_writer = cv2.VideoWriter(
            str(video_path), fourcc, self.fps, (self.video_width, self.video_height)
        )
        
    def end_episode(self):
        """結束並儲存 Episode"""
        if not self._current_data:
            return
            
        print(f"💾 正在儲存 Episode {self.episode_count}...")
        
        # 關閉影片
        if self._video_writer:
            self._video_writer.release()
            self._video_writer = None
            
        # 整理數據
        states = np.array(self._current_data["states"])
        timestamps = np.array(self._current_data["timestamps"])
        num_frames = len(states)
        
        if num_frames == 0:
            print("⚠️ 沒有數據，跳過儲存")
            return

        # 生成 Action (Action[t] = State[t+1])
        actions = np.zeros_like(states)
        if num_frames > 1:
            actions[:-1] = states[1:]
            actions[-1] = states[-1]
        else:
            actions[:] = states[:]
            
        # 儲存 Parquet
        episode_index = self.episode_count
        task_index = 0 
        
        data = {
            "timestamp": timestamps.astype(np.float32),
            "frame_index": np.arange(num_frames, dtype=np.int64),
            "episode_index": np.full(num_frames, episode_index, dtype=np.int64),
            "index": np.arange(self.total_frames, self.total_frames + num_frames, dtype=np.int64),
            "task_index": np.full(num_frames, task_index, dtype=np.int64),
            "observation.state": [row.tolist() for row in states],
            "action": [row.tolist() for row in actions],
            f"observation.images.{self.camera_key}": [
                {
                    "path": f"videos/chunk-000/observation.images.{self.camera_key}/episode_{episode_index:06d}.mp4",
                    "timestamp": float(t)
                }
                for t in timestamps
            ]
        }
        
        df = pd.DataFrame(data)
        parquet_path = self.dataset_path / "data" / "chunk-000" / f"episode_{episode_index:06d}.parquet"
        table = pa.Table.from_pandas(df)
        pq.write_table(table, parquet_path)
        
        # 更新統計
        self.episodes_info.append({
            "episode_index": episode_index,
            "tasks": [self._current_data["task_description"]],
            "length": num_frames
        })
        self.total_frames += num_frames
        self.episode_count += 1
        
        print("✅ 儲存完成!")

    def record_step(self, joints=None, pose=None, gripper=None, frame=None):
        """錄製單幀"""
        if self._current_data is None:
            return

        # 從 interface 讀取 (如果沒傳入)
        if joints is None:
            joints, pose, gripper = self.robot.read_robot_state()
            
        # 正規化夾爪
        gripper_norm = self._normalize_gripper(gripper)
        
        # 組合 state
        state = np.concatenate([joints, [gripper_norm]]).astype(np.float32)
        
        self._current_data["states"].append(state)
        self._current_data["timestamps"].append(time.time() - self._current_data["start_time"])
        
        # 寫入影片
        if frame is not None and self._video_writer is not None:
            self._video_writer.write(frame)

    def run_collection(self, task_description: str, num_episodes: int = 10):
        """
        執行資料收集主迴圈

        Args:
            task_description: 任務描述
            num_episodes: 目標 episode 數量
        """
        print("\n" + "=" * 60)
        print("🤖 Fanuc CRX20ial GR00T 資料收集")
        print("=" * 60)
        print(f"任務: {task_description}")
        print(f"目標: {num_episodes} episodes")
        print("-" * 60)
        print("控制說明:")
        print("  位置: W/S=X, A/D=Y, Q/Z=Z")
        print("  姿態: R/T=W, F/G=P, C/V=R")
        print("  夾爪: O=開, P=關")
        print("  錄製: SPACE=開始/暫停, ENTER=結束episode, ESC=退出")
        print("=" * 60 + "\n")

        period = 1.0 / self.fps

        while self.episode_count < num_episodes and not self.teleop.exit_program:
            # 開始新 episode
            self.start_episode(task_description)
            self.teleop.reset_episode_flag()

            # Episode 錄製迴圈
            while not self.teleop.end_episode and not self.teleop.exit_program:
                loop_start = time.time()

                # 處理鍵盤輸入
                delta_pose = self.teleop.get_delta_pose()
                gripper_cmd = self.teleop.get_gripper_command()

                # 更新目標位姿
                if np.any(delta_pose != 0):
                    print("位置 : ", self.robot.target_pose)
                    print("增量 : ", delta_pose)
                    if delta_pose is None:
                        print("請先按空白鍵進入錄影功能")

                    else:
                        self.robot.target_pose += delta_pose
                        self.robot.send_target_pose(self.robot.target_pose, 'linear')
                # 更新夾爪
                if gripper_cmd is not None:
                    self._gripper_open = gripper_cmd
                    self.robot.send_gripper_command(gripper_cmd)

                # 錄製資料
                if self.teleop.is_recording:
                    self.record_step()

                # 顯示狀態
                self._print_status()

                # 控制迴圈頻率
                elapsed = time.time() - loop_start
                if elapsed < period:
                    time.sleep(period - elapsed)

            # 結束 episode
            self.end_episode()

        # 完成資料集
        self.finalize()

    def _print_status(self):
        """顯示當前狀態"""
        pose = self.robot.current_pose
        joints = self.robot.current_joints_deg
        gripper = self.robot.current_gripper

        frame_count = len(self._current_data["states"]) if self._current_data else 0
        rec_status = "🔴 REC" if self.teleop.is_recording else "⚪ PAUSE"

        status = (
            f"\r{rec_status} | "
            f"EP:{self.episode_count} F:{frame_count:4d} | "
            f"XYZ:[{pose[0]:7.1f},{pose[1]:7.1f},{pose[2]:7.1f}] | "
            f"WPR:[{pose[3]:6.1f},{pose[4]:6.1f},{pose[5]:6.1f}] | "
            f"G:{gripper:5.1f}mm"
        )
        print(status, end='', flush=True)

    def finalize(self):
        """完成資料集"""
        self.teleop.stop()
        self.robot.close()

        self._save_modality_json()
        self._save_info_json()
        self._save_episodes_jsonl()
        self._save_tasks_jsonl()

        print("\n\n" + "=" * 60)
        print("✅ 資料集建立完成!")
        print(f"   路徑: {self.dataset_path}")
        print(f"   Episodes: {self.episode_count}")
        print(f"   總幀數: {self.total_frames}")
        print(f"   任務數: {len(self.tasks_info)}")
        print("=" * 60)

    def _save_modality_json(self):
        config = {
            "state": {
                "single_arm": {"start": 0, "end": 6},
                "gripper": {"start": 6, "end": 7}
            },
            "action": {
                "single_arm": {"start": 0, "end": 6},
                "gripper": {"start": 6, "end": 7}
            },
            "video": {
                self.camera_key: {
                    "original_key": f"observation.images.{self.camera_key}"
                }
            },
            "annotation": {
                "human.task_description": {
                    "original_key": "task_index"
                }
            }
        }
        with open(self.dataset_path / "meta" / "modality.json", "w") as f:
            json.dump(config, f, indent=4)

    def _save_info_json(self):
        info = {
            "codebase_version": "v2.0",
            "robot_type": "fanuc_crx20ial",
            "total_episodes": self.episode_count,
            "total_frames": self.total_frames,
            "total_tasks": len(self.tasks_info),
            "total_videos": self.episode_count,
            "total_chunks": 1,
            "chunks_size": 1000,
            "fps": self.fps,
            "splits": {"train": f"0:{self.episode_count}"},
            "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet",
            "video_path": "videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4",
            "features": {
                "observation.state": {
                    "dtype": "float32",
                    "shape": [7],
                    "names": [["j1", "j2", "j3", "j4", "j5", "j6", "gripper"]]
                },
                "action": {
                    "dtype": "float32",
                    "shape": [7],
                    "names": [["j1", "j2", "j3", "j4", "j5", "j6", "gripper"]]
                },
                f"observation.images.{self.camera_key}": {
                    "dtype": "video",
                    "shape": [self.video_height, self.video_width, 3],
                    "names": ["height", "width", "channel"]
                }
            }
        }
        with open(self.dataset_path / "meta" / "info.json", "w") as f:
            json.dump(info, f, indent=4)

    def _save_episodes_jsonl(self):
        with open(self.dataset_path / "meta" / "episodes.jsonl", "w") as f:
            for ep in self.episodes_info:
                f.write(json.dumps(ep) + "\n")

    def _save_tasks_jsonl(self):
        with open(self.dataset_path / "meta" / "tasks.jsonl", "w") as f:
            for task in self.tasks_info:
                f.write(json.dumps(task) + "\n")


# ============================================================================
# 主程式
# ============================================================================

def main():
    """主程式入口"""

    # 設定參數
    config = {
        # 資料集設定
        "dataset_path": os.path.expanduser("gr00t_data/Fanuc.PickNPlace"),
        "fps": 10,  # 10 Hz (配合機器人控制頻率)

        # 攝影機設定
        "camera_id": 2,
        "camera_key": "ego_view",
        "video_width": 640,
        "video_height": 480,

        # SQL Server 設定
        "sql_server": "127.0.0.1",
        "sql_user": "sa",
        "sql_password": "pass",
        "sql_database": "Fanuc",

        # 夾爪設定
        "gripper_port": "COM7",

        # 遙操作設定
        "pos_step": 5.0,  # 位置步進 (mm)
        "rot_step": 2.0,  # 姿態步進 (度)
    }

    # 任務設定
    task_description = "pick up the red block and place it in the bin"
    num_episodes = 10

    # 建立收集器
    collector = FanucGR00TDataCollector(**config)

    # 開始收集
    try:
        collector.run_collection(task_description, num_episodes)
    except KeyboardInterrupt:
        print("\n\n⚠️ 使用者中斷")
        collector.finalize()


if __name__ == "__main__":
    main()