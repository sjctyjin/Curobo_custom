#!/usr/bin/env python3
"""
================================================================================
Detection to MotionGen Demo (Multiprocessing Version)
================================================================================

使用 multiprocessing 讓偵測在獨立 process 中執行，
解決 Isaac Sim + OpenCV 視窗衝突問題

使用方式:
1. 模擬測試:
   python detection_motiongen_demo.py --robot cr10_ial.yml

2. 連接真實機器人:
   python detection_motiongen_demo.py --robot cr10_ial.yml --sql
"""

import argparse
import os
import time
import numpy as np
import multiprocessing as mp
from multiprocessing import Process, Queue, Value
import ctypes


class ByteTrackWrapper:
    """
    使用 supervision 庫的 ByteTrack 進行物體追蹤
    比簡單的位置追蹤更魯棒，特別適合堆疊物體
    """
    def __init__(self):
        """初始化 ByteTrack 追蹤器"""
        self.use_bytetrack = False
        self.simple_tracker = SimplePositionTracker()
        
        try:
            import supervision as sv
            # 嘗試使用較少的參數以兼容不同版本
            try:
                self.tracker = sv.ByteTrack()
                self.sv = sv
                self.use_bytetrack = True
                print("✅ ByteTrack initialized from supervision library")
            except Exception as e:
                print(f"⚠️ ByteTrack init failed: {e}")
                print("   Falling back to simple position tracker")
        except ImportError:
            print("⚠️ supervision not installed, using simple position tracker")
            print("   Install with: pip install supervision")
    
    def update(self, detections_data, frame_shape=(480, 640)):
        """
        用新的偵測結果更新追蹤器
        
        Args:
            detections_data: list of {
                "position": [x,y,z], 
                "label": str, 
                "confidence": float,
                "bbox": [x1, y1, x2, y2]  # 像素座標
            }
            frame_shape: (height, width) 用於建立 supervision Detections
        
        Returns:
            list of {"track_id": int, "position": [x,y,z], "label": str, "confidence": float}
        """
        import numpy as np
        
        if not detections_data:
            return []
        
        if self.use_bytetrack:
            # 準備 ByteTrack 所需的資料
            boxes = []
            confidences = []
            positions = []
            labels = []
            
            for det in detections_data:
                if "bbox" in det and det["bbox"] is not None:
                    bbox = det["bbox"]
                    boxes.append([bbox[0], bbox[1], bbox[2], bbox[3]])  # xyxy
                    confidences.append(det["confidence"])
                    positions.append(det["position"])
                    labels.append(det["label"])
            
            if not boxes:
                return []
            
            # 建立 supervision Detections
            xyxy = np.array(boxes, dtype=np.float32)
            confidence = np.array(confidences, dtype=np.float32)
            
            sv_detections = self.sv.Detections(
                xyxy=xyxy,
                confidence=confidence
            )
            
            # 執行追蹤
            tracked = self.tracker.update_with_detections(sv_detections)
            
            # 建立結果
            results = []
            for i in range(len(tracked.xyxy)):
                track_id = tracked.tracker_id[i] if tracked.tracker_id is not None else i + 1
                
                # 找到對應的原始偵測（透過 bbox 匹配）
                matched_idx = self._find_matching_detection(tracked.xyxy[i], boxes)
                
                if matched_idx >= 0:
                    results.append({
                        "track_id": int(track_id),
                        "position": positions[matched_idx],
                        "label": labels[matched_idx],
                        "confidence": confidences[matched_idx]
                    })
            
            # 按 track_id 排序
            results.sort(key=lambda x: x["track_id"])
            return results
        else:
            # Fallback 到簡單追蹤器
            return self.simple_tracker.update(detections_data)
    
    def _find_matching_detection(self, tracked_box, original_boxes):
        """找到追蹤 box 對應的原始偵測索引"""
        import numpy as np
        min_dist = float('inf')
        match_idx = -1
        
        tracked_center = np.array([(tracked_box[0] + tracked_box[2]) / 2,
                                    (tracked_box[1] + tracked_box[3]) / 2])
        
        for i, box in enumerate(original_boxes):
            center = np.array([(box[0] + box[2]) / 2, (box[1] + box[3]) / 2])
            dist = np.linalg.norm(tracked_center - center)
            if dist < min_dist:
                min_dist = dist
                match_idx = i
        
        return match_idx
    
    def clear(self):
        """清空追蹤器"""
        if self.use_bytetrack:
            # 重新初始化 ByteTrack（使用預設參數）
            try:
                self.tracker = self.sv.ByteTrack()
            except:
                pass
        self.simple_tracker.clear()


class SimplePositionTracker:
    """簡單的位置追蹤器 - 作為 ByteTrack 的備用方案"""
    def __init__(self, distance_threshold_mm=60):
        self.tracks = {}
        self.next_id = 1
        self.distance_threshold = distance_threshold_mm / 1000
        self.frame_count = 0
    
    def update(self, detections):
        import numpy as np
        self.frame_count += 1
        
        if not detections:
            return []
        
        matched_tracks = {}
        unmatched = list(range(len(detections)))
        
        if self.tracks:
            for det_idx, det in enumerate(detections):
                det_pos = np.array(det["position"][:2])
                best_id, best_dist = None, float('inf')
                
                for tid, track in self.tracks.items():
                    if tid in matched_tracks.values():
                        continue
                    track_pos = np.array(track["position"][:2])
                    dist = np.linalg.norm(det_pos - track_pos)
                    if dist < self.distance_threshold and dist < best_dist:
                        best_dist, best_id = dist, tid
                
                if best_id is not None:
                    matched_tracks[det_idx] = best_id
                    unmatched.remove(det_idx)
        
        results = []
        for det_idx, tid in matched_tracks.items():
            det = detections[det_idx]
            self.tracks[tid]["position"] = det["position"]
            results.append({"track_id": tid, **det})
        
        for det_idx in unmatched:
            det = detections[det_idx]
            tid = self.next_id
            self.next_id += 1
            self.tracks[tid] = {"position": det["position"], "label": det["label"]}
            results.append({"track_id": tid, **det})
        
        results.sort(key=lambda x: x["track_id"])
        return results
    
    def clear(self):
        self.tracks = {}
        self.next_id = 1


def load_robot_settings():
    """Load robot settings from JSON file"""
    import json
    # Use absolute path relative to this script's location
    script_dir = os.path.dirname(os.path.abspath(__file__))
    settings_file = os.path.join(script_dir, "robot_settings.json")
    
    default_settings = {
        "safety": {"desktop_height_limit": -0.300},
        "calibration": {"base_offset_x": 0.0, "base_offset_y": 0.0, "base_offset_z": 0.245, "fanuc_correction_z": -225.0},
        "operation": {"detection_confidence": 0.5, "container_overlap_threshold": 0.03, "at_target_wait_steps": 50, "approach_height_offset": 0.02, "container_approach_height": 0.05}
    }
    
    if not os.path.exists(settings_file):
        print(f"⚠️ Settings file not found: {settings_file}")
        return default_settings
        
    try:
        with open(settings_file, "r") as f:
            loaded = json.load(f)
            # Merge with defaults to ensure all keys exist
            for section in default_settings:
                if section not in loaded:
                    loaded[section] = default_settings[section]
                else:
                    for key in default_settings[section]:
                        if key not in loaded[section]:
                            loaded[section][key] = default_settings[section][key]
            return loaded
    except Exception as e:
        print(f"⚠️ Failed to load settings: {e}")
        return default_settings

def detection_process(target_queue: Queue, running_flag: Value, detect_trigger: Value, query: str, use_sql: bool, min_confidence: float, 
                      shared_offset_x: Value, shared_offset_y: Value, shared_offset_z: Value,
                      shared_cam_enabled: Value = None, shared_cam_x: Value = None, shared_cam_y: Value = None, shared_cam_z: Value = None):
    """
    獨立 process 執行偵測
    這個 process 不會載入 Isaac Sim，所以 OpenCV 視窗可以正常顯示
    
    detect_trigger: 觸發偵測的信號 (1=偵測, 0=等待)
    shared_offset_*: 共享記憶體中的偏移量 (可即時調整)
    """
    import cv2
    import numpy as np
    import time
    
    # 設定這個 process 的 Python path
    import sys
    import os
    egg_pick_place_dir = os.path.dirname(os.path.abspath(__file__))
    if egg_pick_place_dir not in sys.path:
        sys.path.insert(0, egg_pick_place_dir)
    parent_dir = os.path.dirname(egg_pick_place_dir)
    if parent_dir not in sys.path:
        sys.path.insert(0, parent_dir)
    
    try:
        from detection_transform_demo import DetectionWithTransform
        
        print("🔍 [Detection Process] Starting...")
        detector = DetectionWithTransform(use_sql=use_sql)
        tracker = ByteTrackWrapper()  # 使用 ByteTrack
        print("✅ [Detection Process] Initialized with ByteTrack (Trigger Mode)")
        
        # Load settings for limits (re-load here to ensure process has access)
        settings = load_robot_settings()
        SAFE_Z_LIMIT = settings["safety"]["desktop_height_limit"]
        
        print(f"🛡️ Safety Z Limit: {SAFE_Z_LIMIT:.3f}m")
        print(f"🎹 Keyboard Tuning Enabled: Arrow Keys (X/Y), PageUp/Dn (Z)")
        
        while running_flag.value:
            try:
                # 取得當前動態 Offset
                curr_offset_x = shared_offset_x.value
                curr_offset_y = shared_offset_y.value
                curr_offset_z = shared_offset_z.value
                
                # Get Camera Offsets
                cam_offset_x = 0.0
                cam_offset_y = 0.0
                cam_offset_z = 0.0
                if shared_cam_enabled is not None and shared_cam_enabled.value:
                    cam_offset_x = shared_cam_x.value
                    cam_offset_y = shared_cam_y.value
                    cam_offset_z = shared_cam_z.value
                
                # 只有當觸發信號 > 0 時才進行偵測
                if detect_trigger.value > 0:
                    results = detector.detect_and_transform(
                        query=query,
                        visualize=True
                    )
                    
                    # 收集所有有效偵測（包含 bbox 用於 ByteTrack）
                    valid_detections = []
                    if results:
                        import math
                        for det in results:
                            if det["confidence"] < min_confidence:
                                continue
                                
                            if det["position_base"] is not None:
                                pos = det["position_base"].copy() # Copy to avoid modifying original
                                label = det["label"]
                                conf = det["confidence"]
                                bbox = det.get("bbox", None)
                                
                                # === Offset 已在 detection_transform_demo.py 中應用 ===
                                # === 這裡不再重複應用，避免 Z 軸偏差 ===
                                # pos[0] += curr_offset_x + cam_offset_x  # REMOVED - 重複
                                # pos[1] += curr_offset_y + cam_offset_y  # REMOVED - 重複
                                # pos[2] += curr_offset_z + cam_offset_z  # REMOVED - 重複
                                
                                # 過濾 NaN 值
                                if any(math.isnan(p) for p in pos):
                                    continue

                                # 安全高度檢查 (使用 JSON 設定)
                                if pos[2] < SAFE_Z_LIMIT:
                                    # print(f"⚠️ Skip unsafe height Z={pos[2]:.3f} < {SAFE_Z_LIMIT}")
                                    continue
                                
                                valid_detections.append({
                                    "position": pos,
                                    "label": label,
                                    "confidence": conf,
                                    "bbox": bbox  # ByteTrack 需要 bbox
                                })
                    
                    # 用追蹤器更新
                    tracked = tracker.update(valid_detections)
                    
                    # 回傳所有追蹤物體（用於空容器判斷）
                    if tracked:
                        # 建立包含所有偵測結果的資料
                        all_detections = []
                        for t in tracked:
                            all_detections.append({
                                "position": t["position"],
                                "label": t["label"],
                                "confidence": t["confidence"],
                                "track_id": t["track_id"]
                            })
                        
                        # 主目標：ID 最小的物體
                        first_target = tracked[0]
                        pos = first_target["position"]
                        
                        target_data = {
                            "position": pos,
                            "label": first_target["label"],
                            "confidence": first_target["confidence"],
                            "track_id": first_target["track_id"],
                            "all_detections": all_detections  # 包含所有偵測結果
                        }
                        
                        # 放入 queue
                        if not target_queue.full():
                            while not target_queue.empty():
                                try:
                                    target_queue.get_nowait()
                                except:
                                    break
                            target_queue.put(target_data)
                            print(f"🎯 [Detection] ID#{first_target['track_id']} {first_target['label']} ({first_target['confidence']:.2f}) @ X={pos[0]*1000:.0f}mm Y={pos[1]*1000:.0f}mm Z={pos[2]*1000:.0f}mm (Offset: {curr_offset_x*1000:.0f}, {curr_offset_y*1000:.0f}, {curr_offset_z*1000:.0f})")
                else:
                    # 不偵測時，只更新視訊畫面
                    detector.detect_and_transform(query="", visualize=True)
                    time.sleep(0.05)
                
                # OpenCV 視窗事件處理 (30ms wait)
                key = cv2.waitKey(30) & 0xFF
                
                # 退出
                if key == ord('q'):
                    running_flag.value = 0
                    break
                
                # ===== 鍵盤微調 Offset =====
                step = 0.001 # 1mm step
                changed = False
                
                if key == ord('w'): # Up (Y+) for some layouts, or use arrow keys
                    pass 
                
                # Arrow Keys (Linux/Windows difference usually handled by high byte, but cv2.waitKey returns int)
                # Standard Arrow Keys: 
                # Up: 82, Down: 84, Left: 81, Right: 83 (check platform, using typical values or letters)
                # Let's use WASD and IJKL for robustness as arrow keys can be tricky in cv2
                
                if key == ord('i'): # Y+
                    shared_offset_y.value += step
                    changed = True
                elif key == ord('k'): # Y-
                    shared_offset_y.value -= step
                    changed = True
                elif key == ord('j'): # X-
                    shared_offset_x.value -= step
                    changed = True
                elif key == ord('l'): # X+
                    shared_offset_x.value += step
                    changed = True
                elif key == ord('u'): # Z+
                    shared_offset_z.value += step
                    changed = True
                elif key == ord('o'): # Z-
                    shared_offset_z.value -= step
                    changed = True
                
                if changed:
                    print(f"🔧 [Tuning] Offset Updated: X={shared_offset_x.value*1000:.1f}mm, Y={shared_offset_y.value*1000:.1f}mm, Z={shared_offset_z.value*1000:.1f}mm")

            except Exception as e:
                print(f"❌ [Detection] Error: {e}")
                time.sleep(0.5)
                
    except Exception as e:
        print(f"❌ [Detection Process] Failed to initialize: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("🔍 [Detection Process] Stopping...")
        if 'detector' in dir():
            detector.close()
        cv2.destroyAllWindows()


def main():
    # 解析參數
    parser = argparse.ArgumentParser(description="Detection to MotionGen Demo")
    parser.add_argument("--robot", type=str, default="cr10_ial.yml", help="Robot config file")
    parser.add_argument("--external_asset_path", type=str, default=None, help="External asset path for robot URDF")
    parser.add_argument("--external_robot_configs_path", type=str, default=None, help="External robot configs path")
    parser.add_argument("--headless", action="store_true", help="Run in headless mode")
    parser.add_argument("--sql", action="store_true", help="Connect to real robot via SQL")
    parser.add_argument("--query", type=str, default="egg . fruit . black circle . ", help="Detection query")
    parser.add_argument("--confidence", type=float, default=None, help="Minimum confidence threshold (overrides settings if provided)")
    args = parser.parse_args()
    
    # Load Robot Settings
    settings = load_robot_settings()
    
    # Override confidence if provided via CLI
    if args.confidence is not None:
        min_conf = args.confidence
    else:
        min_conf = settings["operation"]["detection_confidence"]

    # 初始化共享 Offset (從設定檔讀取初始化值)
    shared_offset_x = Value(ctypes.c_double, settings["calibration"]["base_offset_x"])
    shared_offset_y = Value(ctypes.c_double, settings["calibration"]["base_offset_y"])
    shared_offset_z = Value(ctypes.c_double, settings["calibration"]["base_offset_z"])
    
    # Camera TCP Offset
    shared_cam_offset_enabled = Value(ctypes.c_bool, settings["calibration"].get("camera_tcp_offset_enabled", False))
    shared_cam_offset_x = Value(ctypes.c_double, settings["calibration"].get("camera_tcp_offset_x", 0.20))
    shared_cam_offset_y = Value(ctypes.c_double, settings["calibration"].get("camera_tcp_offset_y", 0.0))
    shared_cam_offset_z = Value(ctypes.c_double, settings["calibration"].get("camera_tcp_offset_z", 0.0))
    
    # Query logic: Use CLI if provided (and not default), else settings, else default
    # Note: argparse default is set. We check if it differs from default or if we should prefer settings.
    # To keep simple: Use settings query if args.query matches the hardcoded default "egg . fruit ... "
    # But better: just use settings query as the primary source if available.
    
    detection_query = args.query
    if "detection_query" in settings["operation"] and settings["operation"]["detection_query"]:
        # If user didn't explicitly override (this is a heuristic), or we implicitly trust settings more.
        # Given UI Tuner is the goal, let's prefer settings unless CLI is clearly different.
        # Actually, let's just pass the settings one if it exists, otherwise args.
        detection_query = settings["operation"]["detection_query"]

    # ===== 先啟動偵測 Process (在 Isaac Sim 之前) =====
    target_queue = Queue(maxsize=1)
    running_flag = Value(ctypes.c_int, 1)
    detect_trigger = Value(ctypes.c_int, 0)  # 觸發偵測信號 (0=等待, 1=偵測)
    
    detection_proc = Process(
        target=detection_process,
        args=(target_queue, running_flag, detect_trigger, detection_query, args.sql, min_conf,
              shared_offset_x, shared_offset_y, shared_offset_z,
              shared_cam_offset_enabled, shared_cam_offset_x, shared_cam_offset_y, shared_cam_offset_z)
    )
    detection_proc.start()
    print("✅ Detection process started (Trigger Mode)")
    print(f"🔧 Initial Offsets: X={shared_offset_x.value:.3f}, Y={shared_offset_y.value:.3f}, Z={shared_offset_z.value:.3f}")
    
    # 等待偵測 process 初始化
    time.sleep(2.0)
    
    # ===== 然後才載入 Isaac Sim =====
    try:
        import isaacsim
    except ImportError:
        pass
    
    import torch
    from omni.isaac.kit import SimulationApp
    
    simulation_app = SimulationApp({
        "headless": args.headless,
        "width": 1920,
        "height": 1080
    })
    
    # Isaac Sim imports
    from omni.isaac.core import World
    from omni.isaac.core.objects import cuboid, sphere
    from omni.isaac.core.utils.types import ArticulationAction
    
    # CuRobo imports
    from curobo.util.logger import setup_curobo_logger
    from curobo.util.usd_helper import UsdHelper
    from curobo.util_file import get_robot_configs_path, get_world_configs_path, join_path, load_yaml
    from curobo.geom.types import WorldConfig
    from curobo.geom.sdf.world import CollisionCheckerType
    from curobo.wrap.reacher.motion_gen import MotionGen, MotionGenConfig, MotionGenPlanConfig
    from curobo.types.base import TensorDeviceType
    from curobo.types.math import Pose
    from curobo.types.robot import JointState, RobotConfig
    from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel
    from scipy.spatial.transform import Rotation as R
    
    # 本地模組路徑設定
    import sys
    EGG_PICK_PLACE_DIR = os.path.dirname(os.path.abspath(__file__))
    if EGG_PICK_PLACE_DIR not in sys.path:
        sys.path.insert(0, EGG_PICK_PLACE_DIR)
    PARENT_DIR = os.path.dirname(EGG_PICK_PLACE_DIR)
    if PARENT_DIR not in sys.path:
        sys.path.insert(0, PARENT_DIR)
    CUROBO_EXAMPLES_DIR = r"c:\Users\User\Downloads\isaac-sim-4.2\curobo\examples\isaac_sim"
    if CUROBO_EXAMPLES_DIR not in sys.path:
        sys.path.insert(0, CUROBO_EXAMPLES_DIR)
    
    def safe_join_path(path1, path2):
        if isinstance(path2, dict):
            raise ValueError("join_path的第二個參數不能是dict!")
        return os.path.normpath(os.path.join(path1, path2))
    
    print("=" * 60)
    print("Detection to MotionGen Demo (Multiprocessing)")
    print("=" * 60)
    
    # ===== Isaac Sim 設置 =====
    my_world = World(stage_units_in_meters=1.0)
    stage = my_world.stage
    xform = stage.DefinePrim("/World", "Xform")
    stage.SetDefaultPrim(xform)
    stage.DefinePrim("/curobo", "Xform")
    
    # 目標視覺化立方體
    target_cube = cuboid.VisualCuboid(
        "/World/target",
        position=np.array([0.5, 0, 0.5]),
        orientation=np.array([0, 1, 0, 0]),
        color=np.array([1, 0, 0]),
        size=0.05
    )
    
    # CuRobo 設置
    setup_curobo_logger("warn")
    usd_help = UsdHelper()
    tensor_args = TensorDeviceType()
    
    # 載入機器人配置
    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    robot_cfg = load_yaml(safe_join_path(robot_cfg_path, args.robot))
    if "robot_cfg" in robot_cfg:
        robot_cfg = robot_cfg["robot_cfg"]
    
    if args.external_asset_path:
        robot_cfg["kinematics"]["external_asset_path"] = args.external_asset_path
    
    # 載入碰撞世界
    world_cfg_table = WorldConfig.from_dict(
        load_yaml(join_path(get_world_configs_path(), "collision_table.yml"))
    )
    world_cfg_table.cuboid[0].pose[2] -= 0.02
    world_cfg = WorldConfig(cuboid=world_cfg_table.cuboid)
    
    # 設置 USD
    usd_help.load_stage(my_world.stage)
    usd_help.add_world_to_stage(world_cfg, base_frame="/World")
    my_world.scene.add_default_ground_plane()
    
    # 添加機器人
    from helper import add_extensions, add_robot_to_scene
    add_extensions(simulation_app, None)
    robot, robot_prim_path = add_robot_to_scene(robot_cfg, my_world)
    
    my_world.reset()
    my_world.step(render=True)
    
    # 初始化 MotionGen
    motion_gen_config = MotionGenConfig.load_from_robot_config(
        robot_cfg, world_cfg, tensor_args,
        collision_checker_type=CollisionCheckerType.MESH,
        num_trajopt_seeds=12, num_graph_seeds=12
    )
    motion_gen = MotionGen(motion_gen_config)
    
    print("⏳ Warming up MotionGen...")
    motion_gen.warmup(enable_graph=True)
    print("✅ MotionGen is Ready")
    
    # SQL 連接 (可選)
    sql_conn = None
    initial_joints_from_sql = None  # 從 SQL 讀取的初始關節值
    
    if args.sql:
        try:
            import pyodbc
            from config import SQL_CONFIG
            sql_conn = pyodbc.connect(
                f"DRIVER={{ODBC Driver 17 for SQL Server}};"
                f"SERVER={SQL_CONFIG['server']};"
                f"DATABASE={SQL_CONFIG['database']};"
                f"UID={SQL_CONFIG['user']};"
                f"PWD={SQL_CONFIG['password']};"
            )
            print("✅ SQL connected for real robot control")
            
            # 讀取真實機器人的當前關節值
            try:
                cursor = sql_conn.cursor()
                cursor.execute("SELECT J1, J2, J3, J4, J5, J6 FROM Coord_Status")
                row = cursor.fetchone()
                if row:
                    # 注意: SQL 中的 J3 是相對值，需要加上 J2 才是絕對值
                    j1, j2, j3_rel, j4, j5, j6 = [float(x) for x in row]
                    j3_abs = j2 + j3_rel  # J3 絕對角度 = J2 + J3_相對
                    
                    # 轉換成 radians
                    initial_joints_from_sql = np.radians([j1, j2, j3_abs, j4, j5, j6])
                    print(f"📍 Read real robot joints from SQL:")
                    print(f"   J1={j1:.2f}° J2={j2:.2f}° J3={j3_abs:.2f}° J4={j4:.2f}° J5={j5:.2f}° J6={j6:.2f}°")
            except Exception as e:
                print(f"⚠️ Failed to read initial joints from SQL: {e}")
            
            # 讀取真實機器人的當前姿態 (用於保持接近時的姿態)
            # 使用 FK 從初始關節值計算姿態
            initial_orientation_from_sql = None
            if initial_joints_from_sql is not None:
                try:
                    # 建立臨時 JointState 來計算 FK
                    temp_js = JointState(
                        position=tensor_args.to_device(initial_joints_from_sql),
                        joint_names=motion_gen.kinematics.joint_names
                    )
                    fk_result = motion_gen.kinematics.get_state(temp_js.position)
                    initial_orientation_from_sql = fk_result.ee_quaternion[0].cpu().numpy()  # wxyz format
                    print(f"📐 Computed orientation from FK: {initial_orientation_from_sql}")
                except Exception as e:
                    print(f"⚠️ FK computation failed: {e}, will use default orientation")
            else:
                # 如果沒有關節值，嘗試從 WPR 讀取
                try:
                    cursor = sql_conn.cursor()
                    cursor.execute("SELECT W, P, R FROM Coord_Status")
                    row = cursor.fetchone()
                    if row:
                        w, p, r = [float(x) for x in row]
                        from scipy.spatial.transform import Rotation as R_transform
                        # 嘗試不同的 Fanuc 約定
                        rot = R_transform.from_euler('xyz', [r, p, w], degrees=True)
                        quat_xyzw = rot.as_quat()
                        initial_orientation_from_sql = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]])
                        print(f"📐 Read robot orientation: W={w:.2f}° P={p:.2f}° R={r:.2f}°")
                except Exception as e:
                    print(f"⚠️ Failed to read orientation from SQL: {e}")
                
        except Exception as e:
            print(f"⚠️ SQL connection failed: {e}")
    
    # ===== 主迴圈變數 =====
    articulation_controller = None
    cmd_plan = None
    cmd_idx = 0
    step = 0
    idx_list = None
    
    # 狀態機
    from enum import Enum
    class State(Enum):
        SCANNING = "scanning"     # 尋找第一個物體
        APPROACH = "approach"     # 接近第一個物體
        AT_TARGET = "at_target"   # 到達並抓取
        MOVE_TO_INTERMEDIATE = "move_to_intermediate" # 移動到中繼點 (717, 411, 195)
        SCANNING_CONTAINER = "scanning_container"     # 在中繼點尋找容器 (如 mouse)
        APPROACH_CONTAINER = "approach_container"     # 接近容器
        PLACE_OBJECT = "place_object"                 # 放置物體
        RETURNING = "returning"   # 回到原點
    
    # 夾爪控制 (如果連接真實機器人)
    from gripper_control import GripperController
    gripper = None
    if args.sql:
        try:
            gripper = GripperController(port="COM5")
            if gripper.connect():
                # 初始先開啟夾爪
                gripper.release()
            else:
                gripper = None
                print("⚠️ Failed to connect to gripper on COM5")
        except Exception as e:
            print(f"⚠️ Gripper init failed: {e}")
            gripper = None
    
    current_state = State.SCANNING
    # 使用 SQL 讀取的初始關節值作為 home，如果沒有則使用 target_cube 位置
    home_joints = initial_joints_from_sql  # 關節空間目標
    home_position = np.array([0.5, 0.0, 0.5])  # 笛卡爾空間備用
    home_orientation = np.array([0, 1, 0, 0])
    use_joint_space_return = (home_joints is not None)  # 是否使用關節空間返回
    home_recorded = False
    at_target_counter = 0
    AT_TARGET_WAIT_STEPS = settings["operation"]["at_target_wait_steps"]
    past_target_pos = None
    main.occupied_containers = []  # 記錄已放置物體的容器位置 (X, Y)
    
    # 等待物理初始化
    for _ in range(10):
        my_world.step(render=True)
    
    print("\n" + "=" * 60)
    print("Instructions:")
    print("  - Detection window shows in SEPARATE PROCESS")
    print("  - Isaac Sim shows robot and target cube")
    print("  - States: SCANNING → APPROACH → AT_TARGET → RETURNING")
    print("  - Press 'q' in detection window to quit")
    print("=" * 60)
    
    def update_robot_joints(conn, joint_values):
        """更新真實機器人關節值"""
        joint_angles = np.degrees(joint_values)
        
        sql = f"""UPDATE PR_Status 
                 SET X_J1 = '{round(joint_angles[0], 2)}',
                     Y_J2 = '{round(joint_angles[1], 2)}',
                     Z_J3 = '{round(joint_angles[2] - joint_angles[1], 2)}',
                     W_J4 = '{round(joint_angles[3], 2)}',
                     P_J5 = '{round(joint_angles[4], 2)}',
                     R_J6 = '{round(joint_angles[5], 2)}',
                     move = '1',
                     moveType = 'joint',
                     time = '{time.strftime('%Y-%m-%d %H:%M:%S')}'
                 WHERE PR_No = 'PR[4]'"""
        
        try:
            cursor = conn.cursor()
            cursor.execute(sql)
            conn.commit()
        except Exception as e:
            print(f"SQL update error: {e}")
            conn.rollback()
    
    try:
        while simulation_app.is_running() and running_flag.value:
            my_world.step(render=True)
            
            if not my_world.is_playing():
                step += 1
                if step % 100 == 0:
                    print("**** Click Play to start simulation *****")
                continue
            
            step_index = my_world.current_time_step_index
            
            # 初始化控制器
            if articulation_controller is None and step_index > 10:
                try:
                    articulation_controller = robot.get_articulation_controller()
                    robot._articulation_view.initialize()
                    idx_list = [robot.get_dof_index(x) for x in robot_cfg["kinematics"]["cspace"]["joint_names"]]
                    
                    # 使用 SQL 讀取的關節值，或者使用預設值
                    if initial_joints_from_sql is not None:
                        # 強制設定關節位置 multiple times to ensure it sticks
                        robot.set_joint_positions(initial_joints_from_sql, idx_list)
                        
                        # 同時發送 action 讓控制器保持在這個位置
                        init_action = ArticulationAction(
                            initial_joints_from_sql,
                            joint_indices=idx_list,
                            joint_velocities=np.zeros_like(initial_joints_from_sql)
                        )
                        articulation_controller.apply_action(init_action)
                        
                        print("✅ Robot initialized to real robot position from SQL")
                    else:
                        robot.set_joint_positions(robot_cfg["kinematics"]["cspace"]["retract_config"], idx_list)
                        print("✅ Robot initialized to default retract position")
                except Exception as e:
                    print(f"Controller init error: {e}")
                continue
            
            if step_index < 20:
                continue
            
            # 取得機器人狀態
            try:
                sim_js = robot.get_joints_state()
                if sim_js is None:
                    continue
            except:
                continue
            
            # 記錄初始位置
            if not home_recorded and articulation_controller is not None:
                home_position, home_orientation = target_cube.get_world_pose()
                home_recorded = True
                print(f"🏠 Home position recorded: {home_position}")
            
            # ===== 狀態機處理 =====
            
            # **重要**: 只有在 SCANNING 狀態時才觸發偵測，其他狀態強制關閉
            if current_state != State.SCANNING and current_state != State.SCANNING_CONTAINER:
                detect_trigger.value = 0
            
            if current_state == State.SCANNING:
                # 初始化多次偵測收集器和穩定判斷
                if not hasattr(main, 'scan_wait_counter'):
                    main.scan_wait_counter = 0
                if not hasattr(main, 'detection_samples'):
                    main.detection_samples = []  # 收集多次偵測結果
                    main.detection_label = None
                if not hasattr(main, 'scan_arm_settled'):
                    main.scan_arm_settled = False
                    main.scan_last_pos = None
                    main.scan_stable_count = 0
                
                # ===== 等待手臂穩定後才開始偵測 =====
                if not main.scan_arm_settled and sql_conn is not None:
                    try:
                        cursor = sql_conn.cursor()
                        cursor.execute("SELECT X, Y, Z FROM Coord_Status")
                        row = cursor.fetchone()
                        if row:
                            current_pos = np.array([float(x) for x in row])
                            
                            if main.scan_last_pos is not None:
                                pos_diff = np.linalg.norm(current_pos - main.scan_last_pos)
                                
                                if pos_diff < 3:  # 變化量 < 3mm
                                    main.scan_stable_count += 1
                                    if main.scan_stable_count >= 8:  # 連續 3 次穩定
                                        main.scan_arm_settled = True
                                        print(f"✅ [掃描] 手臂已穩定，開始偵測 @ Z={current_pos[2]:.0f}mm")
                                else:
                                    main.scan_stable_count = 0
                            
                            main.scan_last_pos = current_pos
                    except Exception as e:
                        main.scan_arm_settled = True  # 出錯時直接開始
                
                # 只有手臂穩定後才觸發偵測
                if main.scan_arm_settled:
                    detect_trigger.value = 1  # 開始偵測
                    
                    # 從 Queue 取得偵測結果
                    try:
                        target_data = target_queue.get_nowait()
                        target_pos = np.array(target_data["position"])
                        label = target_data["label"]
                        
                        # ===== 過濾無效值 =====
                        is_valid = True
                        
                        # 1. 過濾 NaN
                        if np.any(np.isnan(target_pos)):
                            print(f"⚠️ 跳過 NaN 偵測結果")
                            is_valid = False
                        
                        # 2. 過濾離群值 (Z 軸合理範圍)
                        if is_valid:
                            z_value_mm = target_pos[2] * 1000
                            if z_value_mm > 200 or z_value_mm < -400:  # 超出合理範圍
                                print(f"⚠️ 跳過離群值: Z={z_value_mm:.0f}mm 超出合理範圍 (-400mm ~ 200mm)")
                                is_valid = False
                        
                        # 3. 只抓取 fruit，忽略其他物體 (如 black circle)
                        if is_valid:
                            if "fruit" not in label.lower() and "egg" not in label.lower() and "orange ball" not in label.lower():
                                print(f"⏭️ 跳過非目標物體: {label} (只抓取 fruit/egg/orange ball)")
                                is_valid = False
                        
                        # 只有有效值才收集
                        if is_valid:
                            # 收集偵測樣本
                            main.detection_samples.append(target_pos)
                            main.detection_label = label
                            
                            print(f"📸 [Detection #{len(main.detection_samples)}/3] {label} @ Z={target_pos[2]*1000:.0f}mm")
                        
                        # 收集 3 次後用 IQR 過濾離群值再計算平均
                        if len(main.detection_samples) >= 3:
                            samples_array = np.array(main.detection_samples)
                            
                            # ===== 使用 IQR 過濾 Z 軸離群值 =====
                            z_values = samples_array[:, 2]  # 取 Z 軸
                            q1 = np.percentile(z_values, 25)
                            q3 = np.percentile(z_values, 75)
                            iqr = q3 - q1
                            lower_bound = q1 - 1.5 * iqr
                            upper_bound = q3 + 1.5 * iqr
                            
                            # 過濾有效樣本
                            valid_mask = (z_values >= lower_bound) & (z_values <= upper_bound)
                            valid_samples = samples_array[valid_mask]
                            outlier_count = len(samples_array) - len(valid_samples)
                            
                            if len(valid_samples) >= 2:  # 至少要有 2 個有效樣本
                                avg_pos = np.mean(valid_samples, axis=0)
                                std_pos = np.std(valid_samples, axis=0)
                                
                                print(f"")
                                print(f"======== 多次偵測統計 (IQR Filtered) ========")
                                print(f"總樣本: 3, 有效: {len(valid_samples)}, 離群值: {outlier_count}")
                                print(f"Z 範圍: {lower_bound*1000:.0f}mm ~ {upper_bound*1000:.0f}mm")
                                print(f"平均: X={avg_pos[0]*1000:.0f}mm Y={avg_pos[1]*1000:.0f}mm Z={avg_pos[2]*1000:.0f}mm")
                                print(f"標準差: X={std_pos[0]*1000:.1f}mm Y={std_pos[1]*1000:.1f}mm Z={std_pos[2]*1000:.1f}mm")
                                print(f"==============================================")
                                print(f"")
                                
                                # 使用平均值作為目標位置
                                target_pos = avg_pos
                                
                                # 清空樣本並關閉偵測觸發
                                main.detection_samples = []
                                main.scan_arm_settled = False  # 重設穩定狀態
                                detect_trigger.value = 0
                                
                                # ========== 安全 Z 限制 ==========
                                # 注意: target_pos 已經在 detection_transform_demo.py 中應用了 BASE_FRAME_OFFSET
                                # 所以這裡使用 config.py 的值來回推 (和 detection_transform_demo.py 一致)
                                from config import SAFE_Z_LIMIT, BASE_FRAME_OFFSET
                                MIN_SAFE_FANUC_Z = SAFE_Z_LIMIT
                                
                                # 使用 Config 中的 Base Offset (和 detection_transform_demo.py 一致)
                                base_offset_z = 0.0
                                if BASE_FRAME_OFFSET.get("enabled", False):
                                    base_offset_z = BASE_FRAME_OFFSET["offset_m"][2]
                                
                                fanuc_target_z = target_pos[2] - base_offset_z
                                
                                if fanuc_target_z < MIN_SAFE_FANUC_Z:
                                    print(f"⚠️ Z 安全限制: 回推 Fanuc Z={fanuc_target_z*1000:.0f}mm < {MIN_SAFE_FANUC_Z*1000:.0f}mm")
                                    target_pos[2] = MIN_SAFE_FANUC_Z + base_offset_z
                                    print(f"   → 截斷到 MotionGen Z={target_pos[2]*1000:.0f}mm")
                                
                                # 設定目標位置 (抬高)
                                approach_pos = target_pos.copy()
                                approach_pos[2] += settings["operation"]["approach_height_offset"]
                                
                                # 回推 Fanuc 座標用於顯示
                                fanuc_target_pos = target_pos.copy()
                                fanuc_target_pos[2] -= base_offset_z
                                fanuc_approach_pos = approach_pos.copy()
                                fanuc_approach_pos[2] -= base_offset_z
                                
                                print(f"")
                                print(f"============ 座標追蹤 ============")
                                print(f"[1. 偵測輸出 (給MotionGen用)]")
                                print(f"    目標: X={target_pos[0]*1000:.0f}mm Y={target_pos[1]*1000:.0f}mm Z={target_pos[2]*1000:.0f}mm")
                                print(f"    抬高後: X={approach_pos[0]*1000:.0f}mm Y={approach_pos[1]*1000:.0f}mm Z={approach_pos[2]*1000:.0f}mm")
                                print(f"[2. 回推 Fanuc 座標]")
                                print(f"    目標: Z={fanuc_target_pos[2]*1000:.0f}mm")
                                print(f"    抬高後: Z={fanuc_approach_pos[2]*1000:.0f}mm")
                                print(f"[3. 安全狀態]")
                                if fanuc_approach_pos[2] < -0.25:
                                    print(f"    ⚠️ 仍有風險")
                                else:
                                    print(f"    ✅ 安全")
                                print(f"===================================")
                                print(f"")
                                
                                # ===== 使用固定姿態 (夾爪垂直向下) =====
                                # 固定關節: J1=0, J2=0, J3=0, J4=0, J5=-90°, J6=0
                                # 對應的 WPR: W=-180°, P=0°, R=0°
                                # 這確保夾爪始終垂直於桌面，消除姿態誤差
                                try:
                                    fixed_joints_rad = np.radians([0, 0, 0, 0, -90, 0])
                                    fixed_js = JointState(
                                        position=tensor_args.to_device(fixed_joints_rad),
                                        joint_names=motion_gen.kinematics.joint_names
                                    )
                                    fk_result = motion_gen.kinematics.get_state(fixed_js.position)
                                    target_orientation = fk_result.ee_quaternion[0].cpu().numpy()
                                    print(f"🎯 [MotionGen] Using FIXED downward orientation (J5=-90°)")
                                except Exception as e:
                                    print(f"⚠️ FK for fixed orientation failed: {e}, using default")
                                    target_orientation = np.array([0, 1, 0, 0])
                                
                                target_cube.set_world_pose(
                                    position=approach_pos,
                                    orientation=target_orientation
                                )
                                
                                print(f"🎯 [MotionGen] Received target: {main.detection_label} @ X={target_pos[0]*1000:.0f}mm (avg of 3)")
                                current_state = State.APPROACH
                                cmd_plan = None
                                past_target_pos = None
                            else:
                                print(f"⚠️ 有效樣本不足 ({len(valid_samples)}/2)，重新收集")
                                main.detection_samples = []
                    except:
                        pass  # Queue 為空，繼續掃描
            
            elif current_state == State.APPROACH:
                cube_position, cube_orientation = target_cube.get_world_pose()
                
                if cmd_plan is None or past_target_pos is None:
                    # 精簡 DEBUG: 顯示給 MotionGen 的最終座標
                    print(f"📍 Planning motion to target...")
                    print(f"   [MotionGen] Target(mm)=[{cube_position[0]*1000:.0f}, {cube_position[1]*1000:.0f}, {cube_position[2]*1000:.0f}]")
                    
                    cu_js = JointState(
                        position=tensor_args.to_device(sim_js.positions),
                        velocity=tensor_args.to_device(sim_js.velocities) * 0.0,
                        acceleration=tensor_args.to_device(sim_js.velocities) * 0.0,
                        jerk=tensor_args.to_device(sim_js.velocities) * 0.0,
                        joint_names=robot.dof_names
                    )
                    cu_js = cu_js.get_ordered_joint_state(motion_gen.kinematics.joint_names)
                    
                    ik_goal = Pose(
                        position=tensor_args.to_device(cube_position),
                        quaternion=tensor_args.to_device(cube_orientation)
                    )
                    plan_config = MotionGenPlanConfig(enable_graph=False)
                    result = motion_gen.plan_single(cu_js.unsqueeze(0), ik_goal, plan_config)
                    
                    if result.success.item():
                        cmd_plan = result.get_interpolated_plan()
                        cmd_plan = motion_gen.get_full_js(cmd_plan)
                        idx_list = [robot.get_dof_index(x) for x in robot.dof_names if x in cmd_plan.joint_names]
                        cmd_plan = cmd_plan.get_ordered_joint_state(robot.dof_names)
                        cmd_idx = 0
                        print(f"✅ Motion plan: {len(cmd_plan.position)} waypoints")
                    else:
                        print("❌ Motion planning failed, returning to scanning")
                        current_state = State.SCANNING
                        cmd_plan = None
                    
                    past_target_pos = cube_position.copy()
                
                if cmd_plan is not None and cmd_idx < len(cmd_plan.position):
                    cmd_state = cmd_plan[cmd_idx]
                    art_action = ArticulationAction(
                        cmd_state.position.cpu().numpy(),
                        joint_indices=idx_list
                    )
                    articulation_controller.apply_action(art_action)
                    
                    if sql_conn is not None:
                        update_robot_joints(sql_conn, cmd_state.position.cpu().numpy())
                    
                    cmd_idx += 1
                elif cmd_plan is not None:
                    print("✅ Reached target position (MotionGen)!")
                    print("⏳ 等待實際手臂到達...")
                    
                    current_state = State.AT_TARGET
                    at_target_counter = 0
                    # 初始化穩定檢測變量
                    main.last_sql_pos = None
                    main.stable_count = 0
                    main.arm_settled = False
                    # 保存目標位置用於後續比對
                    main.target_cube_position = cube_position.copy()
            
            elif current_state == State.AT_TARGET:
                # ===== 正確的計數邏輯 =====
                # 問題: at_target_counter 從進入狀態就開始計數，導致穩定時可能已經很大
                # 解決: 分成兩階段 - 穩定前用 at_target_counter (超時保護)
                #                   穩定後用 settled_counter (精確控制抓取時機)
                
                if not hasattr(main, 'settled_counter'):
                    main.settled_counter = 0
                
                # 階段1: 等待穩定 (使用 at_target_counter 超時保護)
                if not main.arm_settled:
                    at_target_counter += 1
                else:
                    # 階段2: 穩定後計數 (使用 settled_counter)
                    main.settled_counter += 1
                
                # ===== 等待實際手臂到達並穩定 =====
                if not main.arm_settled and sql_conn is not None:
                    try:
                        cursor = sql_conn.cursor()
                        cursor.execute("SELECT X, Y, Z FROM Coord_Status")
                        row = cursor.fetchone()
                        if row:
                            current_pos = np.array([float(x) for x in row])
                            
                            if main.last_sql_pos is not None:
                                # 計算位置變化量
                                pos_diff = np.linalg.norm(current_pos - main.last_sql_pos)
                                
                                if pos_diff < 3:  # 變化量 < 3mm 認為穩定
                                    main.stable_count += 1
                                    if main.stable_count >= 5:  # 連續 5 次穩定
                                        main.arm_settled = True
                                        main.settled_counter = 0  # 🔑 關鍵修復：穩定後才開始計數
                                        
                                        # ===== 手臂穩定後座標比對 =====
                                        motiongen_pos = main.target_cube_position * 1000
                                        from config import BASE_FRAME_OFFSET
                                        base_offset = np.array(BASE_FRAME_OFFSET.get("offset_m", [0, 0, 0])) * 1000
                                        fanuc_pos = motiongen_pos - base_offset
                                        
                                        print(f"")
                                        print(f"============ 到點座標比對 (穩定後) ============")
                                        print(f"[MotionGen目標] X={motiongen_pos[0]:.0f}mm Y={motiongen_pos[1]:.0f}mm Z={motiongen_pos[2]:.0f}mm")
                                        print(f"[回推Fanuc]     X={fanuc_pos[0]:.0f}mm Y={fanuc_pos[1]:.0f}mm Z={fanuc_pos[2]:.0f}mm")
                                        print(f"[實際SQL穩定]   X={current_pos[0]:.0f}mm Y={current_pos[1]:.0f}mm Z={current_pos[2]:.0f}mm")
                                        print(f"[偏移值]   X={ settings['calibration']['camera_tcp_offset_x']}mm Y={ settings['calibration']['camera_tcp_offset_y']}mm Z={settings['calibration']['camera_tcp_offset_z']}mm")
                                        print(f"")
                                        print(f"[差異分析]")
                                        print(f"  MotionGen vs SQL: Z差={motiongen_pos[2]-current_pos[2]:.0f}mm")
                                        print(f"  回推Fanuc vs SQL: Z差={fanuc_pos[2]-current_pos[2]:.0f}mm")
                                        if abs(fanuc_pos[2] - current_pos[2]) < 30:
                                            print(f"  → 回推Fanuc與SQL接近，BASE_FRAME_OFFSET正確")
                                        else:
                                            print(f"  → 有{fanuc_pos[2]-current_pos[2]:.0f}mm誤差")
                                        print(f"================================================")
                                        print(f"")
                                else:
                                    main.stable_count = 0  # 重設計數
                                    if at_target_counter % 10 == 0:
                                        print(f"⏳ 等待手臂穩定... 位移={pos_diff:.1f}mm")
                            
                            main.last_sql_pos = current_pos
                    except Exception as e:
                        print(f"⚠️ Failed to read SQL position: {e}")
                        main.arm_settled = True  # 出錯時直接繼續
                        main.settled_counter = 0
                
                # 超時保護：最多等待 3 秒（約 90 幀）
                if at_target_counter > 90 and not main.arm_settled:
                    print("⚠️ 等待手臂穩定超時，繼續執行")
                    main.arm_settled = True
                    main.settled_counter = 0
                
                # ===== 檢查是否是放回模式（容器超時後回抓取位置放下）=====
                if main.arm_settled and hasattr(main, 'place_after_approach') and main.place_after_approach:
                    print("🔓 Placing object back at grasp position...")
                    if gripper:
                        gripper.release()
                    else:
                        print("🔓 (Simulated) Release...")
                    time.sleep(1.0)
                    main.place_after_approach = False
                    main.last_grasp_position = None  # 清空已使用的抓取位置
                    print("📍 Returning to home...")
                    current_state = State.RETURNING
                    cmd_plan = None
                
                # ===== 穩定後才執行抓取 (使用 settled_counter) =====
                elif main.arm_settled and main.settled_counter >= 10:  # 穩定後等待 0.3 秒
                    if not hasattr(main, 'grasp_started') or not main.grasp_started:
                        print("🔒 Attempting grasp...")
                        if gripper:
                            gripper.grasp()
                        else:
                            print("🔒 (Simulated) Grasping...")
                        main.grasp_started = True
                        main.grasp_start_time = main.settled_counter  # 記錄開始抓取的時間點
                
                # ===== 等待夾爪動作完成後才讀取狀態 =====
                if main.arm_settled and hasattr(main, 'grasp_started') and main.grasp_started:
                    # 等待至少 1.5 秒讓夾爪完成動作
                    if main.settled_counter >= main.grasp_start_time + 45:  # 45 幀 ≈ 1.5 秒
                        success = False
                        if gripper:
                            pos, success = gripper.get_status()
                            print(f"📝 Grasp result: Position={pos}, Success={success}")
                        else:
                            success = True # 模擬模式預設成功
                            print(f"📝 (Simulated) Grasp success")
                        main.grasp_started = False  # 重設
                        
                        # 根據結果決定下一步 (必須在同一個 if 區塊內)
                        if success:
                            print("✅ Grasp successful! Moving to INTERMEDIATE position...")
                            # 保存抓取位置，用於容器超時時放回
                            main.last_grasp_position = cube_position.copy()
                            main.last_grasp_orientation = cube_orientation.copy() if cube_orientation is not None else None
                            current_state = State.MOVE_TO_INTERMEDIATE
                            cmd_plan = None
                            past_target_pos = None
                        else:
                            print("❌ Grasp failed (empty). Returning home...")
                            if gripper: gripper.release()
                            
                            if not use_joint_space_return:
                                target_cube.set_world_pose(position=home_position, orientation=home_orientation)
                            current_state = State.RETURNING
                            cmd_plan = None
                            past_target_pos = None

            elif current_state == State.MOVE_TO_INTERMEDIATE:
                if cmd_plan is None:
                    print(f"📍 Planning motion to INTERMEDIATE position...")
                    
                    # 引入 OFFSET 配置
                    from config import BASE_FRAME_OFFSET
                    
                    # 使用者指定的放置位置 (Fanuc World Frame, mm)
                    # 此位置現在作為中繼點
                    intermediate_fanuc = np.array([717.1658, 411.6575, 195.5755]) / 1000.0
                    
                    # 轉換回 MotionGen (Base Link) Frame
                    if BASE_FRAME_OFFSET["enabled"]:
                        offset = np.array(BASE_FRAME_OFFSET["offset_m"])
                        intermediate_pos = intermediate_fanuc - offset
                        print(f"   Applying Base Offset: Fanuc {intermediate_fanuc} - Offset {offset} = {intermediate_pos}")
                    else:
                        intermediate_pos = intermediate_fanuc
                    
                    
                    

                    # 安全高度保護
                    if intermediate_pos[2] < 0.25:
                         print(f"⚠️ Target Z {intermediate_pos[2]:.3f} is too low. Clamping to 0.25m for safety.")
                         intermediate_pos[2] = 0.25

                    # 使用初始姿態
                    if initial_orientation_from_sql is not None:
                        intermediate_quat = initial_orientation_from_sql
                        print(f"   Using Initial Orientation from SQL/FK")
                    else:
                        intermediate_quat = np.array([0, 1, 0, 0]) # Default vertical
                        print(f"   Using Default Vertical Orientation")
                    
                    cu_js = JointState(
                        position=tensor_args.to_device(sim_js.positions),
                        velocity=tensor_args.to_device(sim_js.velocities) * 0.0,
                        acceleration=tensor_args.to_device(sim_js.velocities) * 0.0,
                        jerk=tensor_args.to_device(sim_js.velocities) * 0.0,
                        joint_names=robot.dof_names
                    )
                    cu_js = cu_js.get_ordered_joint_state(motion_gen.kinematics.joint_names)
                    
                    ik_goal = Pose(
                        position=tensor_args.to_device(intermediate_pos),
                        quaternion=tensor_args.to_device(intermediate_quat)
                    )
                    
                    plan_config = MotionGenPlanConfig(enable_graph=False)
                    result = motion_gen.plan_single(cu_js.unsqueeze(0), ik_goal, plan_config)
                    
                    if not result.success.item():
                        print("⚠️ Intermediate planning failed. Trying fallback vertical orientation...")
                        intermediate_quat_vertical = np.array([0, 1, 0, 0]) 
                        ik_goal = Pose(
                            position=tensor_args.to_device(intermediate_pos),
                            quaternion=tensor_args.to_device(intermediate_quat_vertical)
                        )
                        result = motion_gen.plan_single(cu_js.unsqueeze(0), ik_goal, plan_config)

                    if result.success.item():
                        cmd_plan = result.get_interpolated_plan()
                        cmd_plan = motion_gen.get_full_js(cmd_plan)
                        idx_list = [robot.get_dof_index(x) for x in robot.dof_names if x in cmd_plan.joint_names]
                        cmd_plan = cmd_plan.get_ordered_joint_state(robot.dof_names)
                        cmd_idx = 0
                        print(f"✅ Intermediate plan: {len(cmd_plan.position)} waypoints")
                    else:
                        print("❌ Intermediate planning failed, releasing and returning home")
                        if gripper: 
                            gripper.release()
                            time.sleep(1.0)
                        current_state = State.RETURNING
                        cmd_plan = None
                
                if cmd_plan is not None and cmd_idx < len(cmd_plan.position):
                    cmd_state = cmd_plan[cmd_idx]
                    art_action = ArticulationAction(
                        cmd_state.position.cpu().numpy(),
                        joint_indices=idx_list
                    )
                    articulation_controller.apply_action(art_action)
                    if sql_conn is not None:
                        update_robot_joints(sql_conn, cmd_state.position.cpu().numpy())
                    cmd_idx += 1
                elif cmd_plan is not None:
                    print("✅ Reached INTERMEDIATE position!")
                    print("👀 Starting detection for CONTAINER (e.g., mouse)...")
                    
                    # 清空 Queue 以確保讀到的是最新的
                    while not target_queue.empty():
                        try:
                            target_queue.get_nowait()
                        except:
                            break
                            
                    current_state = State.SCANNING_CONTAINER
                    cmd_plan = None
                    past_target_pos = None
                    container_scan_start_time = time.time()  # 開始計時

            elif current_state == State.SCANNING_CONTAINER:
                # 初始化計數器、樣本收集器和穩定判斷
                if not hasattr(main, 'container_scan_counter'):
                    main.container_scan_counter = 0
                if not hasattr(main, 'container_samples'):
                    main.container_samples = []
                if not hasattr(main, 'container_arm_settled'):
                    main.container_arm_settled = False
                    main.container_last_pos = None
                    main.container_stable_count = 0
                
                main.container_scan_counter += 1
                
                # ===== 等待手臂穩定後才開始偵測 =====
                if not main.container_arm_settled and sql_conn is not None:
                    try:
                        cursor = sql_conn.cursor()
                        cursor.execute("SELECT X, Y, Z FROM Coord_Status")
                        row = cursor.fetchone()
                        if row:
                            current_pos = np.array([float(x) for x in row])
                            
                            if main.container_last_pos is not None:
                                pos_diff = np.linalg.norm(current_pos - main.container_last_pos)
                                
                                if pos_diff < 3:  # 變化量 < 3mm
                                    main.container_stable_count += 1
                                    if main.container_stable_count >= 6:  # 連續 6 次穩定
                                        main.container_arm_settled = True
                                        main.container_detect_start_time = time.time()  # 穩定後才開始計時
                                        print(f"✅ [容器掃描] 手臂已穩定，開始偵測 @ Z={current_pos[2]:.0f}mm")
                                else:
                                    main.container_stable_count = 0
                            
                            main.container_last_pos = current_pos
                    except Exception as e:
                        main.container_arm_settled = True  # 出錯時直接開始
                        main.container_detect_start_time = time.time()
                
                # 只有手臂穩定後才觸發偵測
                if main.container_arm_settled:
                    detect_trigger.value = 1  # 開始偵測
                    
                    # 從 Queue 取得偵測結果，尋找容器
                    try:
                        target_data = target_queue.get_nowait()
                        all_detections = target_data.get("all_detections", [target_data])
                        
                        # ===== 空容器過濾邏輯 =====
                        OVERLAP_THRESHOLD_M = settings["operation"]["container_overlap_threshold"]
                        
                        # 分類偵測結果
                        containers = []  # black circle
                        others = []      # egg, fruit, 等其他物體
                        
                        for det in all_detections:
                            pos = det["position"]
                            lbl = det["label"]
                            
                            # 過濾 NaN
                            if any(np.isnan(p) for p in pos):
                                continue
                            
                            if "black circle" in lbl or "circle" in lbl:
                                containers.append(det)
                            elif "egg" in lbl or "fruit" in lbl:
                                others.append(det)
                        
                        print(f"📊 [容器分析] 找到 {len(containers)} 個容器, {len(others)} 個其他物體")
                        
                        # 找空的容器
                        empty_container = None
                        for container in containers:
                            container_pos = np.array(container["position"][:2])  # 只用 X, Y
                            is_empty = True
                            
                            for other in others:
                                other_pos = np.array(other["position"][:2])
                                distance = np.linalg.norm(container_pos - other_pos)
                                
                                if distance < OVERLAP_THRESHOLD_M:
                                    print(f"   ⚠️ 容器 @ ({container_pos[0]*1000:.0f}, {container_pos[1]*1000:.0f}) 已被佔用 (距離 {other['label']}: {distance*1000:.0f}mm)")
                                    is_empty = False
                                    break
                            
                            # 檢查記憶中的已佔用位置
                            if is_empty:
                                for i, occ_pos in enumerate(main.occupied_containers):
                                    occ_pos_arr = np.array(occ_pos)
                                    distance = np.linalg.norm(container_pos - occ_pos_arr)
                                    if distance < OVERLAP_THRESHOLD_M:
                                        print(f"   ⚠️ 容器 @ ({container_pos[0]*1000:.0f}, {container_pos[1]*1000:.0f}) 已在記憶中被佔用 (#{i+1})")
                                        is_empty = False
                                        break
                            
                            if is_empty:
                                empty_container = container
                                print(f"   ✅ 找到空容器 @ ({container_pos[0]*1000:.0f}, {container_pos[1]*1000:.0f})")
                                break
                        
                        # 如果找到空容器，移動到該位置
                        if empty_container is not None:
                            target_pos = np.array(empty_container["position"])
                            label = empty_container["label"]
                            score = empty_container["confidence"]
                            
                            print(f"🎯 [Empty Container Found] {label} ({score:.2f}) @ X={target_pos[0]*1000:.0f}mm Y={target_pos[1]*1000:.0f}mm Z={target_pos[2]*1000:.0f}mm")
                            
                            # 關閉偵測
                            detect_trigger.value = 0
                            main.container_scan_counter = 0
                            
                            # 容器上方接近高度 (從設定檔讀取)
                            approach_pos = target_pos.copy()
                            approach_pos[2] += settings["operation"]["container_approach_height"]

                            # ========== 安全 Z 限制 (防止撞桌子) ==========
                            MIN_SAFE_FANUC_Z = settings["safety"]["desktop_height_limit"]
                            
                            # 使用設定檔中的 Base Offset (需要重新取得，因為這是 local scope)
                            base_offset = np.array([
                                settings["calibration"]["base_offset_x"],
                                settings["calibration"]["base_offset_y"],
                                settings["calibration"]["base_offset_z"]
                            ])
                            
                            fanuc_target_z = target_pos[2] - base_offset[2]
                            
                            if fanuc_target_z < MIN_SAFE_FANUC_Z:
                                print(f"⚠️ [容器放置] Z 安全限制觸發: 回推 Fanuc Z={fanuc_target_z*1000:.0f}mm < {MIN_SAFE_FANUC_Z*1000:.0f}mm")
                                target_pos[2] = MIN_SAFE_FANUC_Z + base_offset[2]
                                print(f"   → 截斷到 MotionGen Z={target_pos[2]*1000:.0f}mm")
                                # 重新計算 approach (雖然 approach 通常比較高，但以防萬一)
                                approach_pos[2] = max(approach_pos[2], target_pos[2] + 0.02)
 
                            
                            # 維持當前姿態 (或 Vertical)
                            if initial_orientation_from_sql is not None:
                                target_orientation = initial_orientation_from_sql
                            else:
                                target_orientation = np.array([0, 1, 0, 0])
                            
                            target_cube.set_world_pose(
                                position=approach_pos,
                                orientation=target_orientation
                            )
                            
                            past_target_pos = approach_pos # 暫存目標
                            current_state = State.APPROACH_CONTAINER
                            cmd_plan = None
                            main.container_arm_settled = False  # 重設穩定狀態
                    except:
                        pass
                
                # 超時檢查 (10秒，從穩定後開始計時)
                if main.container_arm_settled and hasattr(main, 'container_detect_start_time'):
                    if time.time() - main.container_detect_start_time > 10.0:
                        print("⚠️ Container scan timeout (10s).")
                        main.container_scan_counter = 0
                        main.container_samples = []
                        main.container_arm_settled = False  # 重設穩定狀態
                        detect_trigger.value = 0  # 關閉偵測
                        
                        # 如果有保存的抓取位置，先回去放下
                        if hasattr(main, 'last_grasp_position') and main.last_grasp_position is not None:
                            print("📍 Returning to grasp position to place object...")
                            main.return_to_grasp = True
                            target_cube.set_world_pose(
                                position=main.last_grasp_position,
                                orientation=main.last_grasp_orientation if main.last_grasp_orientation is not None else np.array([0, 1, 0, 0])
                            )
                            current_state = State.APPROACH  # 回到接近狀態
                            cmd_plan = None
                            past_target_pos = None
                            main.place_after_approach = True  # 標記到達後要放下
                        else:
                            print("📍 No grasp position saved. Returning home...")
                            current_state = State.RETURNING
                            cmd_plan = None
                            main.release_after_home = True

            elif current_state == State.APPROACH_CONTAINER:
                if cmd_plan is None and past_target_pos is not None:
                    # 精簡 DEBUG: 顯示給 MotionGen 的最終座標
                    print(f"📍 Planning motion to CONTAINER...")
                    print(f"   [MotionGen] Target(mm)=[{past_target_pos[0]*1000:.0f}, {past_target_pos[1]*1000:.0f}, {past_target_pos[2]*1000:.0f}]")
                    
                    cu_js = JointState(
                        position=tensor_args.to_device(sim_js.positions),
                        velocity=tensor_args.to_device(sim_js.velocities) * 0.0,
                        acceleration=tensor_args.to_device(sim_js.velocities) * 0.0,
                        jerk=tensor_args.to_device(sim_js.velocities) * 0.0,
                        joint_names=robot.dof_names
                    )
                    cu_js = cu_js.get_ordered_joint_state(motion_gen.kinematics.joint_names)
                    
                    # 使用初始姿態
                    if initial_orientation_from_sql is not None:
                        cont_quat = initial_orientation_from_sql
                    else:
                        cont_quat = np.array([0, 1, 0, 0])
                        
                    ik_goal = Pose(
                        position=tensor_args.to_device(past_target_pos),
                        quaternion=tensor_args.to_device(cont_quat)
                    )
                    plan_config = MotionGenPlanConfig(enable_graph=False)
                    result = motion_gen.plan_single(cu_js.unsqueeze(0), ik_goal, plan_config)
                    
                    if result.success.item():
                        print(f"✅ Container approach plan found")
                        cmd_plan = result.get_interpolated_plan()
                        cmd_plan = motion_gen.get_full_js(cmd_plan)
                        idx_list = [robot.get_dof_index(x) for x in robot.dof_names if x in cmd_plan.joint_names]
                        cmd_plan = cmd_plan.get_ordered_joint_state(robot.dof_names)
                        cmd_idx = 0
                    else:
                        print("❌ Container approach failed, releasing here and returning")
                        current_state = State.PLACE_OBJECT
                        cmd_plan = None
                
                if cmd_plan is not None and cmd_idx < len(cmd_plan.position):
                    cmd_state = cmd_plan[cmd_idx]
                    art_action = ArticulationAction(
                        cmd_state.position.cpu().numpy(),
                        joint_indices=idx_list
                    )
                    articulation_controller.apply_action(art_action)
                    if sql_conn is not None:
                        update_robot_joints(sql_conn, cmd_state.position.cpu().numpy())
                    cmd_idx += 1
                elif cmd_plan is not None:
                    print("✅ Reached CONTAINER (MotionGen)!")
                    print("⏳ 等待手臂穩定後再釋放...")
                    current_state = State.PLACE_OBJECT
                    cmd_plan = None
                    # 初始化穩定判斷
                    main.place_arm_settled = False
                    main.place_last_pos = None
                    main.place_stable_count = 0
                    main.place_counter = 0

            elif current_state == State.PLACE_OBJECT:
                main.place_counter += 1
                
                # ===== 等待手臂穩定後才釋放 =====
                if not main.place_arm_settled and sql_conn is not None:
                    try:
                        cursor = sql_conn.cursor()
                        cursor.execute("SELECT X, Y, Z FROM Coord_Status")
                        row = cursor.fetchone()
                        if row:
                            current_pos = np.array([float(x) for x in row])
                            
                            if main.place_last_pos is not None:
                                pos_diff = np.linalg.norm(current_pos - main.place_last_pos)
                                
                                if pos_diff < 3:  # 變化量 < 3mm
                                    main.place_stable_count += 1
                                    if main.place_stable_count >= 5:  # 連續 5 次穩定
                                        main.place_arm_settled = True
                                        print(f"✅ [放置] 手臂已穩定 @ Z={current_pos[2]:.0f}mm，釋放夾爪...")
                                else:
                                    main.place_stable_count = 0
                                    if main.place_counter % 10 == 0:
                                        print(f"⏳ 等待手臂穩定... 位移={pos_diff:.1f}mm")
                            
                            main.place_last_pos = current_pos
                    except Exception as e:
                        main.place_arm_settled = True  # 出錯時直接繼續
                
                # 超時保護：最多等待 3 秒（約 90 幀）
                if main.place_counter > 90 and not main.place_arm_settled:
                    print("⚠️ 等待穩定超時，直接釋放")
                    main.place_arm_settled = True
                
                # 手臂穩定後才釋放夾爪
                if main.place_arm_settled:
                    print("🔓 Placing object (Opening Gripper)...")
                    if gripper:
                        gripper.release()
                    else:
                        print("🔓 (Simulated) Release...")
                    
                    # 記錄已放置的容器位置
                    if past_target_pos is not None:
                        container_loc = past_target_pos[:2]
                        main.occupied_containers.append(container_loc)
                        print(f"📝 記錄已佔用容器 @ X={container_loc[0]*1000:.0f}mm Y={container_loc[1]*1000:.0f}mm (Total: {len(main.occupied_containers)})")
                    
                    time.sleep(1.0) # 等待釋放
                    current_state = State.RETURNING
                    cmd_plan = None


            elif current_state == State.RETURNING:
                if cmd_plan is None:
                    print(f"📍 Planning motion to home...")
                    
                    cu_js = JointState(
                        position=tensor_args.to_device(sim_js.positions),
                        velocity=tensor_args.to_device(sim_js.velocities) * 0.0,
                        acceleration=tensor_args.to_device(sim_js.velocities) * 0.0,
                        jerk=tensor_args.to_device(sim_js.velocities) * 0.0,
                        joint_names=robot.dof_names
                    )
                    cu_js = cu_js.get_ordered_joint_state(motion_gen.kinematics.joint_names)
                    
                    if use_joint_space_return and home_joints is not None:
                        # 使用 FK 計算 home 關節對應的末端位姿
                        try:
                            home_js = JointState(
                                position=tensor_args.to_device(home_joints),
                                joint_names=motion_gen.kinematics.joint_names
                            )
                            # 計算 FK
                            fk_result = motion_gen.kinematics.get_state(home_js.position)
                            home_ee_pos = fk_result.ee_position[0].cpu().numpy()
                            home_ee_quat = fk_result.ee_quaternion[0].cpu().numpy()  # wxyz format
                            
                            ik_goal = Pose(
                                position=tensor_args.to_device(home_ee_pos),
                                quaternion=tensor_args.to_device(home_ee_quat)
                            )
                            print(f"   (Return to FK-computed home pose: {home_ee_pos})")
                        except Exception as e:
                            print(f"   FK failed ({e}), using default home position")
                            ik_goal = Pose(
                                position=tensor_args.to_device(home_position),
                                quaternion=tensor_args.to_device(home_orientation)
                            )
                    else:
                        # 使用笛卡爾空間規劃 - 回到固定位置
                        ik_goal = Pose(
                            position=tensor_args.to_device(home_position),
                            quaternion=tensor_args.to_device(home_orientation)
                        )
                        print("   (Using Cartesian-space return)")
                    
                    plan_config = MotionGenPlanConfig(enable_graph=False)
                    result = motion_gen.plan_single(cu_js.unsqueeze(0), ik_goal, plan_config)
                    
                    if result.success.item():
                        cmd_plan = result.get_interpolated_plan()
                        cmd_plan = motion_gen.get_full_js(cmd_plan)
                        idx_list = [robot.get_dof_index(x) for x in robot.dof_names if x in cmd_plan.joint_names]
                        cmd_plan = cmd_plan.get_ordered_joint_state(robot.dof_names)
                        cmd_idx = 0
                        print(f"✅ Return plan: {len(cmd_plan.position)} waypoints")
                    else:
                        print("❌ Return planning failed")
                        current_state = State.SCANNING
                        cmd_plan = None
                
                if cmd_plan is not None and cmd_idx < len(cmd_plan.position):
                    cmd_state = cmd_plan[cmd_idx]
                    art_action = ArticulationAction(
                        cmd_state.position.cpu().numpy(),
                        joint_indices=idx_list
                    )
                    articulation_controller.apply_action(art_action)
                    
                    if sql_conn is not None:
                        update_robot_joints(sql_conn, cmd_state.position.cpu().numpy())
                    
                    cmd_idx += 1
                elif cmd_plan is not None:
                    print("🏠 Returned to home!")
                    
                    # 檢查是否需要回原點後釋放夾爪（超時情況）
                    if hasattr(main, 'release_after_home') and main.release_after_home:
                        print("🔓 Releasing gripper after timeout...")
                        if gripper:
                            gripper.release()
                            time.sleep(0.5)
                        main.release_after_home = False
                    
                    print("🔄 Resuming scanning...")
                    # 重設計數器和追蹤 ID（準備抓取下一個物體）
                    main.scan_wait_counter = 0
                    main.current_track_id = None  # 清空追蹤 ID
                    print("🔓 [追蹤] 已清空追蹤 ID，準備抓取下一個物體")
                    # 清空 Queue 中的舊座標，避免立即跳到舊目標
                    while not target_queue.empty():
                        try:
                            target_queue.get_nowait()
                        except:
                            break
                    current_state = State.SCANNING
                    cmd_plan = None
                    
    except KeyboardInterrupt:
        print("\n⚠️ Interrupted")
    finally:
        running_flag.value = 0
        detection_proc.join(timeout=3.0)
        if detection_proc.is_alive():
            detection_proc.terminate()
        if sql_conn:
            sql_conn.close()
        simulation_app.close()


if __name__ == "__main__":
    # Windows 需要這個來正確處理 multiprocessing
    mp.freeze_support()
    main()
