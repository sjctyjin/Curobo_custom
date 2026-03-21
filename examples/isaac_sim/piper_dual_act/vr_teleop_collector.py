#!/usr/bin/env python3
"""
================================================================================
Fanuc CRX20ial + 夾爪 資料收集腳本 (SQL 通訊 + VR 遙操作)
================================================================================

VR 控制說明 (Oculus Quest 3):
    A 鍵: 設定參考原點 (歸零) - 記錄當前手柄與機器人位置
    B 鍵: 啟動/停止 跟隨模式
    扳機 (Trigger): 控制夾爪 (按下=開/關, 視邏輯而定)
    手柄移動: 控制機器人 XYZ 位移 (相對於參考原點)

依賴:
    pip install pymssql pyserial numpy pandas pyarrow opencv-python
    oculus_reader (需確認路徑)
"""

import sys
import os
import time
import numpy as np
import threading
import asyncio
import json
import threading
import websockets
from scipy.spatial.transform import Rotation as R
import pandas as pd
# 加入 oculus_reader 路徑 (假設在 D:\Github\oculus_reader)
# sys.path.append(r"D:\Github\oculus_reader")

# 移除舊的 OculusReader 依賴，改用 WebXR
HAS_OCULUS = False


class WebXRReader:
    """
    WebXR WebSocket 伺服器
    接收來自 Quest 瀏覽器的控制器數據
    """

    def __init__(self, port=8765):
        self.port = port
        self.latest_data = {"r": None, "l": None, "buttons": {}}
        self.running = True
        self.thread = threading.Thread(target=self._run_server_thread, daemon=True)
        self.thread.start()
        print(f"🌐 WebXR Server listening on 0.0.0.0:{port}")

    def _run_server_thread(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)

        async def runner():
            async with websockets.serve(self._handler, "0.0.0.0", self.port):
                await asyncio.Future()  # run forever

        loop.run_until_complete(runner())

    async def _handler(self, websocket):
        print("🔗 Quest Connected!")
        try:
            async for message in websocket:
                try:
                    data = json.loads(message)
                    # 轉換矩陣格式 (List -> Numpy)
                    if data.get('r'):
                        # WebXR matrix is column-major 4x4 list
                        mat = np.array(data['r']).reshape(4, 4).T  # Transpose to row-major if needed?
                        # Actually WebXR/OpenGL is column-major. Numpy is row-major.
                        # If we receive [m0, m1, m2, m3, m4...] (column-major)
                        # reshape(4,4) in numpy gives:
                        # [[m0, m1, m2, m3],
                        #  [m4, m5, m6, m7]...]
                        # This effectively transposes it to Row-Major representation of the Column-Major data.
                        # So accessing [3,0] (x), [3,1] (y), [3,2] (z) works if it's treated as row-major.
                        # Let's keep it simple: Transpose to get standard row-major matrix where T is at bottom/right?
                        # Wait, if input is column-major flat list:
                        # [Rx, Ry, Rz, 0, Ux, Uy, Uz, 0, -Fx, -Fy, -Fz, 0, Tx, Ty, Tz, 1]
                        # np.array(list).reshape(4,4, order='F') would reconstruct it correctly as 4x4.
                        mat = np.array(data['r']).reshape((4, 4), order='F')
                        self.latest_data['r'] = mat

                    if data.get('buttons'):
                        self.latest_data['buttons'] = data['buttons']

                except json.JSONDecodeError:
                    pass
        except websockets.exceptions.ConnectionClosed:
            print("❌ Quest Disconnected")

    def get_transformations_and_buttons(self):
        """
        模擬 OculusReader 的介面
        Returns:
            transformations: dict {'r': 4x4 matrix, ...}
            buttons: dict {'A': bool, ...}
        """
        return {'r': self.latest_data['r']}, self.latest_data['buttons']


# 導入原有的 SQL 介面與資料收集類別 (假設在同一目錄)
# 為了避免循環導入或路徑問題，這裡我們直接複製 FanucSQLInterface 的邏輯，
# 或者如果 teleop_collector.py 在同一層，可以直接 import
try:
    from teleop_collector import FanucSQLInterface, FanucGR00TDataCollector
except ImportError as e:
    # 如果無法導入，我們可能需要把 FanucSQLInterface 複製過來
    # 這裡假設使用者會把此腳本放在跟 teleop_collector.py 同一層
    print(f"⚠️ 無法導入 teleop_collector: {e}")
    sys.exit(1)


class VRTeleop:
    """
    VR 手柄遙操作控制器
    """

    def __init__(self, interface: FanucSQLInterface):
        self.interface = interface
        # self.reader = OculusReader(ip_address="192.168.1.126") if HAS_OCULUS else None
        self.reader = WebXRReader()  # 使用 WebXR

        # 狀態變數
        self.active = False  # 是否正在跟隨
        self.is_recording = False  # 是否正在錄製 (與 active 同步)
        self.last_a = False
        self.last_b = False
        self.last_trigger = False

        # 參考座標 (歸零點)
        self.ref_vr_pos = None  # [x, y, z]
        self.ref_robot_pose = None  # [x, y, z, w, p, r]

        # 控制參數
        self.scale_factor = 0.01  # 位移縮放比例 (1.0 = 1:1 移動)
        # VR 座標系與機器人座標系的轉換可能需要調整
        # 假設 VR: X右, Y上, Z後 (或是其他定義，需實測)
        # 機器人: X前, Y左, Z上 (Fanuc 通常定義)
        # 這裡先做簡單的直接映射，使用者可能需要根據實際體感調整

        print("VR Teleop 初始化完成")
        print("請在 Quest 瀏覽器開啟: http://<PC_IP>:8000/vr_client.html")
        print("按 'A' 設定原點，按 'B' 開始/停止跟隨")

    def process_input(self):
        """
        讀取 VR 輸入並更新機器人目標
        """
        if not self.reader:
            return

        # 讀取 VR 數據
        transformations, buttons = self.reader.get_transformations_and_buttons()

        # 這裡我們主要使用右手 (right)
        if 'r' not in transformations or transformations['r'] is None:
            return

        # 取得右手位置 (4x4 矩陣)
        # oculus_reader 回傳的是 numpy array
        vr_pose_mat = transformations['r']
        # 提取 Translation (x, y, z)
        # 注意: WebXR 座標系: X右, Y上, Z後 (Meters)
        current_vr_pos = vr_pose_mat[:3, 3]

        # 讀取按鍵
        # buttons 是一個 dict, e.g., {'A': False, 'B': False, 'rightTrig': [0.0], ...}
        btn_a = buttons.get('A', False)
        btn_b = buttons.get('B', False)
        trigger = buttons.get('rightTrig', [0.0])[0]
        
        # 讀取搖桿
        right_stick = buttons.get('rightStick', [0.0, 0.0])  # [X, Y]
        left_stick = buttons.get('leftStick', [0.0, 0.0])    # [X, Y]

        # =========================================
        # A 鍵: 設定原點 (Zeroing)
        # =========================================
        if btn_a and not self.last_a:
            # 記錄當前 VR 位置與姿態
            self.ref_vr_pos = current_vr_pos.copy()
            self.ref_vr_rot = vr_pose_mat[:3, :3].copy()  # 3x3 旋轉矩陣

            # 記錄當前機器人位置 (從 SQL 讀取到的)
            self.ref_robot_pose = self.interface.current_pose.copy()

            # 將機器人當前 WPR (Euler XYZ) 轉為旋轉矩陣/四元數以便計算
            # Fanuc WPR 通常是 XYZ 固定角 (Extrinsic) 或 ZYX 內在角 (Intrinsic)
            # 這裡假設是標準 Euler XYZ (degrees)
            w, p, r = self.ref_robot_pose[3], self.ref_robot_pose[4], self.ref_robot_pose[5]
            self.ref_robot_rot_obj = R.from_euler('xyz', [w, p, r], degrees=True)

            print(f"🏠 原點已設定!")
            print(f"  VR Ref Pos: {self.ref_vr_pos}")
            print(f"  Robot Ref Pose: {self.ref_robot_pose}")

        self.last_a = btn_a

        # =========================================
        # B 鍵: 切換跟隨模式 (Toggle Active)
        # =========================================
        if btn_b and not self.last_b:
            if self.ref_vr_pos is not None:
                self.active = not self.active
                status = "🟢 啟動跟隨" if self.active else "🔴 停止跟隨"
                print(f"🎮 {status}")
            else:
                print("⚠️ 請先按 A 鍵設定原點")

        self.last_b = btn_b

        # =========================================
        # 夾爪控制 (Trigger)
        # =========================================
        # is_trigger_pressed = trigger > 0.5
        # if is_trigger_pressed != self.last_trigger:
        #     if is_trigger_pressed:
        #         new_state = 0 if self.interface.target_gripper_cmd == 1 else 1
        #         self.interface.target_gripper_cmd = new_state
        #         print(f"夾爪切換: {new_state}")
        # self.last_trigger = is_trigger_pressed
        if trigger > 0.5:
            self.interface.target_gripper_cmd = 0
        else:
            self.interface.target_gripper_cmd = 1  # 修正: 改為單個等號（賦值）
        # =========================================
        # 機器人移動控制 (搖桿 + 姿態)
        # =========================================
        if self.active and self.ref_vr_pos is not None and self.ref_robot_pose is not None:
            # --- 1. 位置控制 (Joystick) ---
            # 右搖桿: X (左右), Y (前後) -> Robot X, Y
            # 左搖桿: Y (前後) -> Robot Z
            # 搖桿範圍: -1.0 ~ 1.0
            # 死區處理
            deadzone = 0.1
            def apply_deadzone(val):
                return val if abs(val) > deadzone else 0.0
            
            stick_rx = apply_deadzone(right_stick[0])  # 左右
            stick_ry = apply_deadzone(right_stick[1])  # 前後
            stick_ly = apply_deadzone(left_stick[1])   # 前後
            
            # 映射到機器人座標 (mm/frame)
            # 調整這個速度因子來控制靈敏度
            joystick_speed = 50.0  # mm per frame at full stick
            
            # ⚠️ 重要：使用當前位置累加，而不是參考位置
            # 這樣搖桿才能持續移動，而不是回到原點
            target_x = self.interface.current_pose[0] - (stick_ry * joystick_speed)  # 右搖桿前後 -> X
            target_y = self.interface.current_pose[1] + (stick_rx * joystick_speed)  # 右搖桿左右 -> Y
            target_z = self.interface.current_pose[2] - (stick_ly * joystick_speed)  # 左搖桿前後 -> Z

            # --- 2. 姿態控制 (Orientation) ---
            # 取得當前 VR 旋轉矩陣
            curr_vr_rot = vr_pose_mat[:3, :3]

            # 計算 VR 手柄的「相對旋轉」 (Delta)
            r_vr_ref = R.from_matrix(self.ref_vr_rot)
            r_vr_curr = R.from_matrix(curr_vr_rot)
            r_delta = r_vr_ref.inv() * r_vr_curr

            # 取得相對旋轉的 Euler Angles (XYZ)
            delta_wpr = r_delta.as_euler('xyz', degrees=True)

            # 方案 A: 使用旋轉矩陣（避免 Gimbal Lock）
            # 將 VR 的相對旋轉應用到機器人的參考姿態
            r_robot_target = self.ref_robot_rot_obj * r_delta
            target_wpr_full = r_robot_target.as_euler('xyz', degrees=True)

            # 方案 B: 單獨調整各軸（保留微調能力）
            # 您可以選擇要用哪些軸的增量控制
            use_individual_control = True  # 設為 False 則使用完整旋轉矩陣
            
            if use_individual_control:
                # 個別軸控制：只取 delta 的特定分量
                # 調整縮放因子來控制靈敏度
                scale_w = 0.01  # W 軸靈敏度
                scale_p = 0.01  # P 軸靈敏度
                scale_r = 0.01  # R 軸靈敏度
                
                # 您可以選擇映射方式：
                # 選項 1: 直接映射 (可能有耦合)
                target_w = self.ref_robot_pose[3] + delta_wpr[2] * scale_w
                target_p = self.ref_robot_pose[4] + delta_wpr[0] * scale_p
                target_r = self.ref_robot_pose[5] + delta_wpr[1] * scale_r
                
                # 選項 2: 從旋轉矩陣結果中選擇性使用某些軸
                # target_w = target_wpr_full[0]  # 使用矩陣計算的 W
                # target_p = self.ref_robot_pose[4]  # 鎖定 P
                # target_r = self.ref_robot_pose[5]  # 鎖定 R
            else:
                # 使用完整旋轉矩陣結果（最穩定）
                # target_w = target_wpr_full[0]
                # target_p = target_wpr_full[1]
                # target_r = target_wpr_full[2]
                # 只映射 RX -> W (Robot Roll)
                # 機器人 W = 參考 W + VR Delta RX
                target_w = self.ref_robot_pose[3] + delta_wpr[2]*0.5# 不變
                target_p = self.ref_robot_pose[4] - delta_wpr[0]*0.5
                target_r = self.ref_robot_pose[5] + delta_wpr[1]*0.1# 不變

            # Debug 輸出
            # print(f"\rDelta WPR: [{delta_wpr[0]:.2f}, {delta_wpr[1]:.2f}, {delta_wpr[2]:.2f}]", end='')

            # 更新 Interface 的目標
            self.interface.target_pose = np.array([
                target_x, target_y, target_z,
                target_w, target_p, target_r
            ])


class VRDataCollector(FanucGR00TDataCollector):
    """
    繼承原本的資料收集器，改用 VR 控制
    """

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        # 保存原本的鍵盤控制器用於流程控制 (ESC, ENTER)
        self.kb_teleop = self.teleop
        # 替換主要 teleop 為 VRTeleop 用於機器人控制
        self.teleop = VRTeleop(self.robot)

    def start_episode(self, task_description):
        """開始新的 Episode"""
        print(f"🎬 初始化 Episode {self.episode_count + 1}...")
        self._current_data = {
            "task_description": task_description,
            "states": [],
            "actions": [],  # 這裡我們之後會補上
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
        # 這是模仿學習常見的做法 (預測下一幀狀態)
        actions = np.zeros_like(states)
        if num_frames > 1:
            actions[:-1] = states[1:]
            actions[-1] = states[-1]
        else:
            actions[:] = states[:]

        # 儲存 Parquet
        episode_index = self.episode_count
        task_index = 0  # 暫時設為 0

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
        """錄製單幀 (覆寫或補充)"""
        # 如果父類別有 record_step，我們需要確保它能正常運作
        # 但因為父類別的 record_step 依賴 _current_data，我們已經重新定義了
        # 所以這裡我們實作自己的 record_step

        if self._current_data is None:
            return

        # 1. 記錄狀態 (Joints + Gripper)
        # 假設 state = [J1...J6, Gripper] (7維)
        # 或是 [X,Y,Z,W,P,R, Gripper] ?
        # 根據 teleop_collector 的 info.json，state 是 7維
        # names: [["j1", "j2", "j3", "j4", "j5", "j6", "gripper"]]

        # 從 interface 讀取 (如果沒傳入)
        if joints is None:
            joints, pose, gripper = self.interface.read_robot_state()

        # 正規化夾爪
        gripper_norm = self._normalize_gripper(gripper)

        # 組合 state
        # 注意: joints 是弧度
        state = np.concatenate([joints, [gripper_norm]]).astype(np.float32)

        self._current_data["states"].append(state)
        self._current_data["timestamps"].append(time.time() - self._current_data["start_time"])

        # 2. 寫入影片
        if frame is not None and self._video_writer is not None:
            self._video_writer.write(frame)
        elif self._video_writer is not None:
            # 如果沒有 frame (例如沒開相機)，寫入黑畫面?
            pass

    def run_collection(self, task_description, num_episodes):
        """
        主迴圈 (覆寫父類別方法)
        """
        print("\n" + "=" * 60)
        print("🤖 Fanuc CRX20ial VR 資料收集")
        print("=" * 60)
        print("控制說明:")
        print("  VR A鍵: 設定原點")
        print("  VR B鍵: 啟動/停止跟隨 (同時控制錄製)")
        print("  鍵盤 ENTER: 結束當前 Episode 並存檔")
        print("  鍵盤 ESC:   退出程式")
        print("=" * 60 + "\n")

        while self.episode_count < num_episodes and not self.kb_teleop.exit_program:
            # self.start_episode(task_description)
            # 重置狀態
            self.teleop.active = False
            self.kb_teleop.reset_episode_flag()

            print(f"🎬 開始測試 (按 VR B鍵開始跟隨)")

            while not self.kb_teleop.end_episode and not self.kb_teleop.exit_program:
                loop_start = time.time()

                # 0. 更新機器人狀態 (重要!)
                self.robot.read_robot_state()

                # 1. 讀取 VR 輸入並更新目標
                self.teleop.process_input()

                # 2. 發送控制命令 (SQL)
                if self.teleop.active:
                    self.robot.send_target_pose(self.robot.target_pose)
                    # Debug 顯示
                    print(f"\rTarget: {self.robot.target_pose[:3]} | WPR: {self.robot.target_pose[3:]}", end='',
                          flush=True)

                self.robot.send_gripper_command(self.robot.target_gripper_cmd == 1)

                # 3. 錄製邏輯 (暫時關閉)
                # 綁定 VR 的 Active 狀態 = 錄製狀態
                self.teleop.is_recording = self.teleop.active
                self.is_recording = self.teleop.active

                # if self.is_recording:
                #     self.record_step()

                # 顯示狀態
                # self._print_status()

                # 控制迴圈頻率
                dt = 1.0 / self.fps
                elapsed = time.time() - loop_start
                if elapsed < dt:
                    time.sleep(dt - elapsed)

            # self.end_episode()

        # self.finalize()


if __name__ == "__main__":
    # 設定參數 (與 teleop_collector 相同)
    config = {
        "dataset_path": os.path.expanduser("gr00t_data/Fanuc.VR.PickNPlace"),
        "fps": 10,
        "camera_id": 2,
        "camera_key": "ego_view",
        "video_width": 640,
        "video_height": 480,
        "sql_server": "192.168.1.105",
        "sql_user": "sa",
        "sql_password": "pass",
        "sql_database": "Fanuc",
        "gripper_port": "COM5",
        "pos_step": 5.0,
        "rot_step": 2.0,
    }

    collector = VRDataCollector(**config)

    # 執行
    try:
        collector.run_collection("VR Teleoperation Task", 10)
    except KeyboardInterrupt:
        collector.finalize()
