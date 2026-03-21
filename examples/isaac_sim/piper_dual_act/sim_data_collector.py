from omni.isaac.kit import SimulationApp

# 啟動 Isaac Sim (必須在最前面)
simulation_app = SimulationApp({"headless": False})

import sys
import os
import time
import json
import numpy as np
import pandas as pd
import pyarrow as pa
import pyarrow.parquet as pq
from pathlib import Path
from PIL import Image

# Isaac Sim Core
from omni.isaac.core import World
from omni.isaac.core.utils.stage import get_current_stage
from omni.isaac.core.utils.prims import get_prim_at_path
from omni.isaac.core.articulations import Articulation
from omni.isaac.sensor import Camera
import omni.isaac.core.utils.numpy.rotations as rot_utils
import carb

# 引入鍵盤控制 (沿用之前的邏輯)
try:
    from pynput import keyboard
except ImportError:
    print("請安裝 pynput: pip install pynput")
    sys.exit(1)

# 引入場景設定 (假設 setup_isaac_scene.py 在同一目錄)
# 注意：我們需要稍微修改 setup_isaac_scene 以便作為模組呼叫，
# 或者我們直接把 setup 的邏輯複製過來以確保獨立性。
# 為了方便，這裡我們直接整合 setup 的邏輯。

from omni.isaac.core.objects import FixedCuboid, DynamicCylinder
from omni.isaac.core.utils.stage import add_reference_to_stage
from pxr import Gf, UsdGeom, Sdf, Usd

class SimDataCollector:
    def __init__(self, dataset_path="gr00t_sim_data"):
        self.dataset_path = Path(dataset_path)
        self.fps = 30 # 模擬可以跑快一點
        self.dt = 1.0 / self.fps
        
        # 建立目錄
        (self.dataset_path / "data" / "chunk-000").mkdir(parents=True, exist_ok=True)
        (self.dataset_path / "meta").mkdir(parents=True, exist_ok=True)
        (self.dataset_path / "videos" / "chunk-000" / "observation.images.ego_view").mkdir(parents=True, exist_ok=True)

        # 初始化 World
        self.world = World(stage_units_in_meters=1.0)
        self.world.scene.add_default_ground_plane()
        
        # 載入場景
        self._setup_scene()
        
        # 初始化機器人控制器
        self.robot = Articulation("/World/Robot")
        self.world.scene.add(self.robot)
        
        # 初始化相機介面
        self.camera = Camera(
            prim_path=self.camera_path,
            resolution=(640, 480),
        )
        self.camera.initialize()
        
        # 鍵盤狀態
        self.pressed_keys = set()
        self.listener = keyboard.Listener(on_press=self._on_press, on_release=self._on_release)
        self.listener.start()
        
        # 錄製狀態
        self.is_recording = False
        self.episode_count = 0
        self.total_frames = 0
        self.current_episode_data = None
        self.episodes_info = []
        self.tasks_info = []
        
        # 機器人控制參數
        self.joint_vel_scale = 0.5
        self.gripper_val = 0.0 # 0=Open, 1=Close (模擬中可能相反，視定義而定)

    def _setup_scene(self):
        """建立場景 (整合 setup_isaac_scene.py 的邏輯)"""
        # 1. 載入機器人
        robot_usd_path = r"C:\\Users\\User\\Downloads\\isaac-sim-4.2\\curobo\\src\\curobo\\content\\assets\\robot\\crx_description\\crx10ia_l.xx\\crx10ia_l.xx.usd"
        add_reference_to_stage(usd_path=robot_usd_path, prim_path="/World/Robot")
        
        # 2. 桌子與瓶子
        self.world.scene.add(FixedCuboid(
            prim_path="/World/Table", name="table",
            position=np.array([0.8, 0, 0.4]), scale=np.array([0.6, 1.0, 0.8]),
            color=np.array([0.7, 0.7, 0.7])
        ))
        self.world.scene.add(DynamicCylinder(
            prim_path="/World/Bottle", name="bottle",
            position=np.array([0.8, 0, 0.9]), scale=np.array([0.03, 0.03, 0.2]),
            color=np.array([0.0, 0.0, 1.0]), mass=0.5
        ))
        
        # 3. 尋找法蘭並架設相機
        stage = get_current_stage()
        robot_prim = stage.GetPrimAtPath("/World/Robot")
        target_link_path = None
        
        # 搜尋 link_6
        for prim in Usd.PrimRange(robot_prim):
            if prim.GetName().endswith("link_6"):
                target_link_path = prim.GetPath().pathString
                break
        
        if not target_link_path:
            print("⚠️ 找不到 link_6，相機將架設在 World 下")
            camera_parent = "/World"
        else:
            camera_parent = target_link_path
            
        self.camera_path = f"{camera_parent}/D435_EyeInHand"
        cam_prim = UsdGeom.Camera.Define(stage, self.camera_path).GetPrim()
        
        # 設定參數
        cam_obj = UsdGeom.Camera(cam_prim)
        cam_obj.GetFocalLengthAttr().Set(14.0)
        cam_obj.GetHorizontalApertureAttr().Set(19.24)
        
        # 設定 Pose
        xform = UsdGeom.Xformable(cam_prim)
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.10, -0.05))
        xform.AddRotateXYZOp().Set(Gf.Vec3d(-20, 180, 0))
        
        # 切換視角
        simulation_app.update()
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        if viewport:
            viewport.camera_path = self.camera_path

    def _on_press(self, key):
        try: k = key.char.lower()
        except: k = key
        self.pressed_keys.add(k)
        
        if key == keyboard.Key.space:
            self.is_recording = not self.is_recording
            print(f"錄製狀態: {self.is_recording}")
        elif key == keyboard.Key.enter:
            self.save_episode()
        elif key == keyboard.Key.esc:
            self.close()

    def _on_release(self, key):
        try: k = key.char.lower()
        except: k = key
        self.pressed_keys.discard(k)

    def get_action_from_keys(self):
        """簡單的關節速度控制 (6軸)"""
        # 這裡簡化：假設前6個關節是手臂
        dof_vel = np.zeros(self.robot.num_dof)
        
        # 簡單映射：1/2, 3/4, 5/6 控制 J1, J2, J3...
        # 為了好操作，我們改用 Cartesian 比較直覺，但在 Sim 中直接控 Joint 比較簡單
        # 這裡示範 J1, J2, J3
        if 'w' in self.pressed_keys: dof_vel[1] = 1.0 # J2 下
        if 's' in self.pressed_keys: dof_vel[1] = -1.0 # J2 上
        if 'a' in self.pressed_keys: dof_vel[0] = 1.0 # J1 左
        if 'd' in self.pressed_keys: dof_vel[0] = -1.0 # J1 右
        if 'q' in self.pressed_keys: dof_vel[2] = 1.0 # J3 下
        if 'e' in self.pressed_keys: dof_vel[2] = -1.0 # J3 上
        
        # 夾爪
        if 'o' in self.pressed_keys: self.gripper_val = 0.0 # Open
        if 'p' in self.pressed_keys: self.gripper_val = 1.0 # Close
        
        # 設定夾爪關節 (假設最後幾個是夾爪)
        # 需要知道夾爪的 DOF Index
        # 這裡暫時忽略夾爪的實際動作，只記錄指令
        
        return dof_vel * self.joint_vel_scale

    def run(self):
        self.world.reset()
        print("模擬開始... 按 SPACE 錄製, ENTER 存檔")
        
        while simulation_app.is_running():
            self.world.step(render=True)
            
            # 1. 取得控制
            dof_vel = self.get_action_from_keys()
            self.robot.set_joint_velocities(dof_vel)
            
            # 2. 錄製資料
            if self.is_recording:
                self.record_step()
                
    def record_step(self):
        if self.current_episode_data is None:
            self.current_episode_data = {
                "states": [], "images": [], "timestamps": [], "start_time": time.time()
            }
            
        # 取得狀態
        joint_pos = self.robot.get_joint_positions()
        # 取得影像
        rgba = self.camera.get_rgba()
        rgb = rgba[:, :, :3]
        
        # 存入暫存
        state = np.concatenate([joint_pos[:6], [self.gripper_val]]) # 假設前6軸 + 夾爪
        self.current_episode_data["states"].append(state)
        self.current_episode_data["images"].append(rgb)
        self.current_episode_data["timestamps"].append(time.time() - self.current_episode_data["start_time"])

    def save_episode(self):
        if not self.current_episode_data: return
        
        ep_idx = self.episode_count
        print(f"正在儲存 Episode {ep_idx}...")
        
        states = np.array(self.current_episode_data["states"])
        images = self.current_episode_data["images"]
        timestamps = np.array(self.current_episode_data["timestamps"])
        
        # 生成 Action (Action[t] = State[t+1])
        actions = np.zeros_like(states)
        if len(states) > 1:
            actions[:-1] = states[1:]
            actions[-1] = states[-1]
        else:
            actions[:] = states[:]
            
        # 儲存影片
        video_path = self.dataset_path / "videos" / "chunk-000" / "observation.images.ego_view" / f"episode_{ep_idx:06d}.mp4"
        self._save_video(images, video_path)
        
        # 儲存 Parquet
        data = {
            "timestamp": timestamps,
            "observation.state": [s.tolist() for s in states],
            "action": [a.tolist() for a in actions],
            "observation.images.ego_view": [
                {"path": f"videos/chunk-000/observation.images.ego_view/episode_{ep_idx:06d}.mp4", "timestamp": t}
                for t in timestamps
            ]
        }
        df = pd.DataFrame(data)
        pq.write_table(pa.Table.from_pandas(df), self.dataset_path / "data" / "chunk-000" / f"episode_{ep_idx:06d}.parquet")
        
        self.episode_count += 1
        self.current_episode_data = None
        print("✅ 儲存完成")

    def _save_video(self, images, path):
        import cv2
        h, w, _ = images[0].shape
        out = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (w, h))
        for img in images:
            out.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        out.release()

    def close(self):
        self.listener.stop()
        simulation_app.close()
        sys.exit()

if __name__ == "__main__":
    collector = SimDataCollector()
    collector.run()
