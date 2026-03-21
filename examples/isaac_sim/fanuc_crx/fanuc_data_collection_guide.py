#!/usr/bin/env python3
"""
================================================================================
Fanuc CRX20ial + 夾爪 (7-DOF) 資料收集完整指南
================================================================================

這個腳本展示如何從 Fanuc CRX20ial 機器人收集資料並建立 GR00T 資料集

前置需求:
1. 安裝必要套件: pip install pandas pyarrow numpy opencv-python
2. 確保可以從 Fanuc 控制器讀取關節角度
3. 準備好錄影設備 (USB 攝影機或其他)

資料收集流程:
1. 設定機器人通訊 (FANUC Karel/SNPX 或其他)
2. 設定攝影機
3. 執行示範動作同時記錄
4. 儲存為 GR00T 格式
"""

import json
import os
from pathlib import Path
from datetime import datetime
from typing import Optional, List, Tuple
import numpy as np
import pandas as pd
import pyarrow as pa
import pyarrow.parquet as pq

# 如果有 OpenCV，用於錄製影片
try:
    import cv2

    HAS_OPENCV = True
except ImportError:
    HAS_OPENCV = False
    print("警告: OpenCV 未安裝，無法錄製影片")


class FanucCRX20DataCollector:
    """
    Fanuc CRX20ial 資料收集器

    使用方法:
    1. 初始化收集器
    2. 開始錄製 (start_episode)
    3. 每個控制週期呼叫 record_step()
    4. 結束錄製 (end_episode)
    5. 完成資料集 (finalize)
    """

    def __init__(
            self,
            dataset_path: str,
            fps: int = 30,
            camera_id: int = 0,
            camera_key: str = "ego_view",
            video_width: int = 640,
            video_height: int = 480
    ):
        """
        Args:
            dataset_path: 資料集儲存路徑
            fps: 資料收集頻率 (Hz)
            camera_id: OpenCV 攝影機 ID
            camera_key: 攝影機名稱
            video_width: 影片寬度
            video_height: 影片高度
        """
        self.dataset_path = Path(dataset_path)
        self.fps = fps
        self.camera_id = camera_id
        self.camera_key = camera_key
        self.video_width = video_width
        self.video_height = video_height

        # 機器人配置
        self.arm_dof = 6
        self.gripper_dof = 1
        self.total_dof = 7

        # 建立目錄
        self._create_directories()

        # 狀態追蹤
        self.episode_count = 0
        self.total_frames = 0
        self.episodes_info = []
        self.tasks_info = []

        # 當前 episode 的暫存資料
        self._current_episode_data = None
        self._video_writer = None
        self._cap = None

    def _create_directories(self):
        """建立目錄結構"""
        (self.dataset_path / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)
        (self.dataset_path / "meta").mkdir(parents=True, exist_ok=True)
        (self.dataset_path / "videos" / "chunk-000" / f"observation.images.{self.camera_key}").mkdir(
            parents=True, exist_ok=True
        )

    def start_episode(self, task_description: str):
        """
        開始錄製新的 episode

        Args:
            task_description: 任務描述 (英文)
        """
        # 添加任務
        task_index = self._add_task(task_description)

        # 初始化暫存
        self._current_episode_data = {
            "states": [],
            "actions": [],
            "timestamps": [],
            "task_description": task_description,
            "task_index": task_index
        }

        # 開始錄影
        if HAS_OPENCV:
            self._start_video_recording()

        print(f"開始錄製 Episode {self.episode_count}: {task_description}")

    def _start_video_recording(self):
        """開始錄影"""
        video_path = (
                self.dataset_path / "videos" / "chunk-000" /
                f"observation.images.{self.camera_key}" /
                f"episode_{self.episode_count:06d}.mp4"
        )

        # 開啟攝影機
        self._cap = cv2.VideoCapture(self.camera_id)
        self._cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.video_width)
        self._cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.video_height)
        self._cap.set(cv2.CAP_PROP_FPS, self.fps)

        # 建立影片寫入器
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        self._video_writer = cv2.VideoWriter(
            str(video_path),
            fourcc,
            self.fps,
            (self.video_width, self.video_height)
        )

    def record_step(
            self,
            joint_positions: np.ndarray,
            gripper_state: float,
            action_joints: np.ndarray,
            action_gripper: float,
            timestamp: Optional[float] = None
    ):
        """
        記錄一個時間步的資料

        Args:
            joint_positions: 6個關節角度 [j1, j2, j3, j4, j5, j6] (弧度)
            gripper_state: 夾爪狀態 (0=關閉, 1=打開，或連續值)
            action_joints: 動作指令 - 6個關節 (弧度)
            action_gripper: 動作指令 - 夾爪
            timestamp: 時間戳 (可選，會自動計算)
        """
        if self._current_episode_data is None:
            raise RuntimeError("請先呼叫 start_episode()")

        # 組合 state 和 action
        state = np.concatenate([joint_positions, [gripper_state]]).astype(np.float32)
        action = np.concatenate([action_joints, [action_gripper]]).astype(np.float32)

        # 時間戳
        if timestamp is None:
            frame_count = len(self._current_episode_data["states"])
            timestamp = frame_count / self.fps

        # 儲存
        self._current_episode_data["states"].append(state)
        self._current_episode_data["actions"].append(action)
        self._current_episode_data["timestamps"].append(timestamp)

        # 錄影
        if HAS_OPENCV and self._cap is not None:
            ret, frame = self._cap.read()
            if ret and self._video_writer is not None:
                self._video_writer.write(frame)

    def end_episode(self):
        """結束當前 episode 的錄製"""
        if self._current_episode_data is None:
            raise RuntimeError("沒有正在錄製的 episode")

        # 停止錄影
        if self._video_writer is not None:
            self._video_writer.release()
            self._video_writer = None
        if self._cap is not None:
            self._cap.release()
            self._cap = None

        # 轉換為 numpy arrays
        states = np.array(self._current_episode_data["states"])
        actions = np.array(self._current_episode_data["actions"])
        timestamps = np.array(self._current_episode_data["timestamps"])

        # 儲存 parquet
        self._save_episode_parquet(
            states=states,
            actions=actions,
            timestamps=timestamps,
            task_index=self._current_episode_data["task_index"],
            task_description=self._current_episode_data["task_description"]
        )

        # 重置
        self._current_episode_data = None
        self.episode_count += 1

        print(f"Episode {self.episode_count - 1} 完成 ({len(states)} frames)")

    def _add_task(self, task_description: str) -> int:
        """添加任務"""
        for task in self.tasks_info:
            if task["task"] == task_description:
                return task["task_index"]

        task_index = len(self.tasks_info)
        self.tasks_info.append({
            "task_index": task_index,
            "task": task_description
        })
        return task_index

    def _save_episode_parquet(
            self,
            states: np.ndarray,
            actions: np.ndarray,
            timestamps: np.ndarray,
            task_index: int,
            task_description: str
    ):
        """儲存 episode 為 parquet"""
        num_frames = len(states)
        episode_index = self.episode_count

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
            "tasks": [task_description],
            "length": num_frames
        })
        self.total_frames += num_frames

    def finalize(self):
        """完成資料集"""
        self._save_modality_json()
        self._save_info_json()
        self._save_episodes_jsonl()
        self._save_tasks_jsonl()

        print("\n" + "=" * 60)
        print("✓ 資料集建立完成!")
        print(f"  路徑: {self.dataset_path}")
        print(f"  Episodes: {self.episode_count}")
        print(f"  總幀數: {self.total_frames}")
        print(f"  任務數: {len(self.tasks_info)}")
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
# 範例: 模擬 Fanuc 機器人資料收集
# ============================================================================

def simulate_fanuc_data_collection():
    """
    模擬從 Fanuc 機器人收集資料

    實際使用時，你需要替換以下部分:
    1. get_fanuc_joint_positions() - 從機器人讀取關節角度
    2. get_gripper_state() - 讀取夾爪狀態
    3. send_command_to_robot() - 發送指令給機器人
    """

    # 初始化收集器
    collector = FanucCRX20DataCollector(
        dataset_path="/home/claude/Fanuc.Demo",
        fps=30,
        camera_id=0,  # USB 攝影機 ID
        camera_key="ego_view",
        video_width=640,
        video_height=480
    )

    # 模擬收集 3 個 episodes
    for episode_idx in range(3):

        # 開始錄製
        collector.start_episode(
            task_description="pick up the red block and place it in the bin"
        )

        # 模擬錄製 100 個時間步 (約 3.3 秒 @ 30fps)
        for step in range(100):
            # ============================================
            # 這裡替換成實際的機器人讀取程式碼
            # ============================================

            # 模擬讀取 Fanuc 關節角度 (6 個關節)
            # 實際: joint_positions = get_fanuc_joint_positions()
            joint_positions = np.random.randn(6) * 0.1  # 模擬資料

            # 模擬讀取夾爪狀態 (0-1)
            # 實際: gripper_state = get_gripper_state()
            gripper_state = np.random.rand() * 0.5 + 0.25  # 模擬資料

            # 模擬動作指令 (下一個目標位置)
            # 實際: action = your_teleoperation_input
            action_joints = np.random.randn(6) * 0.05
            action_gripper = np.random.rand() * 0.1

            # 記錄這一步
            collector.record_step(
                joint_positions=joint_positions,
                gripper_state=gripper_state,
                action_joints=action_joints,
                action_gripper=action_gripper
            )

        # 結束這個 episode
        collector.end_episode()

    # 完成資料集
    collector.finalize()


# ============================================================================
# 範例: 實際 Fanuc 機器人連接 (示意程式碼)
# ============================================================================

class FanucRobotInterface:
    """
    Fanuc 機器人介面 (示意)

    實際實作需要根據你的通訊方式:
    - FANUC Karel/SNPX
    - ROS/ROS2 + fanuc_ros_driver
    - TCP/IP 直接通訊
    - 其他
    """

    def __init__(self, ip: str = "192.168.1.100", port: int = 18735):
        self.ip = ip
        self.port = port
        # self.connect()

    def get_joint_positions(self) -> np.ndarray:
        """
        讀取 6 軸關節角度 (弧度)

        Returns:
            np.ndarray: shape (6,) - [J1, J2, J3, J4, J5, J6]
        """
        # 實際實作範例 (使用 socket):
        #
        # import socket
        # sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        # sock.connect((self.ip, self.port))
        # sock.send(b"GET_JOINT_POS")
        # response = sock.recv(1024)
        # joint_positions = self._parse_response(response)
        # return np.deg2rad(joint_positions)  # 轉換為弧度

        raise NotImplementedError("請實作你的 Fanuc 通訊介面")

    def get_gripper_state(self) -> float:
        """
        讀取夾爪狀態

        Returns:
            float: 0.0 (完全關閉) 到 1.0 (完全打開)
        """
        raise NotImplementedError("請實作你的夾爪通訊介面")

    def set_joint_positions(self, positions: np.ndarray, gripper: float):
        """
        設定目標關節位置

        Args:
            positions: 6 軸目標角度 (弧度)
            gripper: 夾爪目標狀態 (0-1)
        """
        raise NotImplementedError("請實作你的 Fanuc 通訊介面")


# ============================================================================
# 主程式
# ============================================================================

if __name__ == "__main__":
    print("=" * 60)
    print("Fanuc CRX20ial GR00T 資料集收集範例")
    print("=" * 60)

    # 執行模擬收集
    simulate_fanuc_data_collection()