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
    獨立 process 執行偵測 (YOLO-World 版本)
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
        print("🔍 [Detection Process] Step 1: Importing modules...")
        # ===== 使用 YOLO-World 偵測器 =====
        from yolo_world_detector import YOLOWorldDetector
        print("✅ YOLOWorldDetector imported")
        
        from coordinate_transform import MatrixHandEyeTransform  # 🔑 修正：使用正確的 class 名稱
        print("✅ MatrixHandEyeTransform imported")
        
        from config import HAND_EYE_CALIBRATION, BASE_FRAME_OFFSET, CAMERA_TO_TCP_OFFSET
        print("✅ Config imported")
        
        print("🔍 [Detection Process] Step 2: Initializing YOLO-World detector...")
        # 初始化 YOLO-World 偵測器
        detector = YOLOWorldDetector(
            use_realsense=True,
            confidence_threshold=min_confidence
        )
        print("✅ YOLO-World detector initialized")
        
        print("🔍 [Detection Process] Step 3: Initializing coordinate transform...")
        # 初始化座標轉換 (與 detection_transform_demo.py 相同)
        transform = MatrixHandEyeTransform(
            camera_to_end_matrix=HAND_EYE_CALIBRATION["camera_to_end_matrix"],
            position_unit=HAND_EYE_CALIBRATION.get("matrix_position_unit", "m"),
            swap_camera_xy=HAND_EYE_CALIBRATION.get("swap_camera_xy", False),
            negate_camera_x=HAND_EYE_CALIBRATION.get("negate_camera_x", False),
            negate_camera_y=HAND_EYE_CALIBRATION.get("negate_camera_y", False),
            negate_result_z=HAND_EYE_CALIBRATION.get("negate_result_z", False),
            negate_camera_z=HAND_EYE_CALIBRATION.get("negate_camera_z", False),
            camera_tcp_offset_mm=HAND_EYE_CALIBRATION.get("camera_tcp_offset_mm", 0.0)
        )
        use_matrix_mode = True  # 矩陣模式
        print("✅ Coordinate transform initialized")
        
        print("🔍 [Detection Process] Step 4: Connecting to SQL (if enabled)...")
        # SQL Interface (可選)
        sql_interface = None
        if use_sql:
            try:
                import sys
                print(f"🐛 [DEBUG] sys.path[0]: {sys.path[0]}")
                print(f"🐛 [DEBUG] Current Working Directory: {os.getcwd()}")
                

                from sql_interface import FanucSQLInterface
                sql_interface = FanucSQLInterface()
                print(f"✅ SQL connected: {sql_interface.server}")  # 顯示連接的 IP
            except Exception as e:
                print(f"⚠️ SQL connection failed: {e}")
        else:
            print("ℹ️ SQL disabled (use_sql=False)")
        
        tracker = ByteTrackWrapper()  # 使用 ByteTrack
        tracker.use_bytetrack = False # 強制使用 SimplePositionTracker 以避免過濾問題
        print("✅ [Detection Process] Initialized with YOLO-World + SimplePositionTracker (Forced)")
        #print("✅ [Detection Process] Initialized with YOLO-World + ByteTrack (Trigger Mode)")
        
        # Load settings for limits (re-load here to ensure process has access)
        settings = load_robot_settings()
        SAFE_Z_LIMIT = settings["safety"]["desktop_height_limit"]
        
        print(f"🛡️ Safety Z Limit: {SAFE_Z_LIMIT:.3f}m")
        print(f"🎹 Keyboard Tuning Enabled: IJKL (X/Y), UO (Z)")
        
        # 追蹤是否已顯示 fallback 警告
        fallback_warning_shown = [False]  # 用 list 來允許 closure 修改
        
        def get_robot_pose_with_wpr():
            """取得機器人位姿 (mm, degrees)"""
            if sql_interface is not None:
                try:
                    # read_robot_state returns: (joints_rad, pose, gripper, timestamp)
                    # pose is [X, Y, Z, W, P, R]
                    _, pose, _, _ = sql_interface.read_robot_state()
                    x, y, z, w, p, r = pose
                    return np.array([x, y, z]), (w, p, r)
                except Exception as e:
                    if not fallback_warning_shown[0]:
                        print(f"⚠️ [EE POSE] SQL read error: {e}, using FALLBACK!")
                        fallback_warning_shown[0] = True
            else:
                if not fallback_warning_shown[0]:
                    print(f"⚠️ [EE POSE] sql_interface is None, using FALLBACK!")
                    fallback_warning_shown[0] = True
            # Fallback: 固定位姿 (用於測試)
            return np.array([800.0, 0.0, 400.0]), (-180.0, 0.0, 0.0)
        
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
                
                # 只有當觸發信號 >= 1 時才進行偵測 (1=初次偵測, 2=二次偵測)
                if detect_trigger.value >= 1:
                    # 🔑 調試：顯示當前 trigger 值
                    if detect_trigger.value == 2:
                        print(f"🔄 [Detection Process] Trigger={detect_trigger.value}, Phase 1 二次偵測執行中...")
                    # Manually get frames for visualization customization
                    color_img, depth_img = detector.get_frames()
                    if color_img is not None:
                         vis_img = color_img.copy()
                    else:
                         vis_img = None

                    # ===== YOLO-World 純偵測 (不用最高點邏輯) =====
                    # Pass images manually to disable internal visualization
                    all_dets = detector.detect(
                        text_queries=query,
                        image=color_img,
                        depth_image=depth_img,
                        visualize=False 
                    )
                    
                    # 🔑 調試：顯示偵測數量
                    if detect_trigger.value == 2 and len(all_dets) > 0:
                         print(f"   [Debug] Raw Dets: {len(all_dets)} | {[d.get('label') for d in all_dets]}")
                    elif detect_trigger.value == 2 and len(all_dets) == 0:
                         if time.time() % 1.0 < 0.1:
                            print(f"   [Debug] No detections found in Phase 1 frame")
                    
                    # 取得機器人位姿並做座標轉換
                    ee_pos, ee_wpr = get_robot_pose_with_wpr()
                    
                    # 收集所有有效偵測（包含 bbox 用於 ByteTrack）
                    valid_detections = []
                    
                    for det in all_dets:
                        # 基礎資訊
                        label = det.get("label", "object")
                        conf = det.get("confidence", 0)
                        bbox = det.get("bbox")
                        
                        # 視覺化 bbox
                        if vis_img is not None and bbox is not None:
                            x1, y1, x2, y2 = bbox
                            cv2.rectangle(vis_img, (x1, y1), (x2, y2), (0, 255, 0), 2)
                            cv2.putText(vis_img, f"{label} {conf:.2f}", (x1, y1-20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                        if conf < min_confidence:
                            continue
                        
                        pos_cam = det.get("position_3d")
                        if pos_cam is None:
                            continue
                        
                        # ===== 座標轉換 (與 detection_transform_demo.py 相同) =====
                        point_camera = np.array(pos_cam)
                        point_base = transform.transform_point(point_camera, ee_pos, ee_wpr)
                        
                        # ===== 應用偏移補償 (優先使用 robot_settings.json) =====
                        # Camera TCP Offset
                        cam_tcp_offset_x = 0.0
                        cam_tcp_offset_y = 0.0
                        cam_tcp_offset_z = 0.0
                        
                        # 優先從 settings 讀取
                        if settings and settings.get("calibration", {}).get("camera_tcp_offset_enabled", False):
                            cam_tcp_offset_x = settings["calibration"].get("camera_tcp_offset_x", 0.0)
                            cam_tcp_offset_y = settings["calibration"].get("camera_tcp_offset_y", 0.0)
                            cam_tcp_offset_z = settings["calibration"].get("camera_tcp_offset_z", 0.0)
                        elif CAMERA_TO_TCP_OFFSET.get("enabled", False):
                            # 回落到 config.py
                            cfg_offset = CAMERA_TO_TCP_OFFSET.get("offset_m", [0, 0, 0])
                            cam_tcp_offset_x = cfg_offset[0]
                            cam_tcp_offset_y = cfg_offset[1]
                            cam_tcp_offset_z = cfg_offset[2]
                            
                        point_base = point_base + np.array([cam_tcp_offset_x, cam_tcp_offset_y, cam_tcp_offset_z])
                        
                        # Base Frame Offset
                        base_off_x = 0.0
                        base_off_y = 0.0
                        base_off_z = 0.0
                        
                        # 優先從 settings 讀取
                        if settings and settings.get("calibration", {}).get("base_offset_z", 0) != 0:
                             base_off_x = settings["calibration"].get("base_offset_x", 0.0)
                             base_off_y = settings["calibration"].get("base_offset_y", 0.0)
                             base_off_z = settings["calibration"].get("base_offset_z", 0.0)
                        elif BASE_FRAME_OFFSET.get("enabled", False):
                            # 回落到 config.py
                            cfg_base_offset = BASE_FRAME_OFFSET.get("offset_m", [0, 0, 0])
                            base_off_x = cfg_base_offset[0]
                            base_off_y = cfg_base_offset[1]
                            base_off_z = cfg_base_offset[2]
                            
                        point_base = point_base + np.array([base_off_x, base_off_y, base_off_z])
                        
                        # 視覺化 Base Coordinates
                        if vis_img is not None and bbox is not None:
                            x1, y1 = bbox[0], bbox[1]
                            coord_text = f"Base:({point_base[0]*1000:.0f}, {point_base[1]*1000:.0f}, {point_base[2]*1000:.0f})"
                            cv2.putText(vis_img, coord_text, (x1, y1-5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
                        
                        # 過濾 NaN 值
                        import math
                        if any(math.isnan(p) for p in point_base):
                            continue
                        
                        # 安全高度檢查
                        if point_base[2] < SAFE_Z_LIMIT:
                            continue
                        
                        valid_detections.append({
                            "position": point_base.tolist(),
                            "label": label,
                            "confidence": conf,
                            "bbox": bbox
                        })
                    
                    if vis_img is not None:
                        # 添加 Phase 指示器
                        if detect_trigger.value == 2:  # Phase 1 二次偵測
                            cv2.putText(vis_img, "Phase 1 Re-Detection", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
                        cv2.imshow("YOLO-Tracker + Base Coords", vis_img)

                    # 用追蹤器更新
                    tracked = tracker.update(valid_detections)
                    
                    # 🔑 調試：顯示有效偵測和追蹤結果
                    if detect_trigger.value == 1 and len(all_dets) > 0 and len(tracked) == 0 and time.time() % 2.0 < 0.1:
                        print(f"   [調試] all_dets={len(all_dets)}, valid_detections={len(valid_detections)}, tracked={len(tracked)}")
                        if len(valid_detections) == 0:
                            print(f"   [調試] 全部偵測被過濾 (pos_cam=None 或 nan 或 Z太低)")
                    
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
                        
                        # ===== 過濾有效目標 (只抓取 egg/fruit/orange ball) =====
                        valid_targets = []
                        for t in tracked:
                            lbl = t["label"].lower()
                            if "egg" in lbl or "fruit" in lbl or "orange ball" in lbl:
                                valid_targets.append(t)
                        
                        # 🔑 重要修改：即使沒有 valid_targets，也要把 all_detections 放入 queue
                        # 這樣 SCANNING_CONTAINER 狀態才能收到 cup 的偵測結果
                        
                        # 組裝 target_data
                        if valid_targets:
                            # 🔑 按 Z 軸高度排序（Z 值越大表示越高，優先抓取最上面的）
                            valid_targets.sort(key=lambda t: t["position"][2], reverse=True)
                            
                            # 使用 Z 軸最高的作為主目標
                            first_target = valid_targets[0]
                            pos = first_target["position"]
                            
                            if len(valid_targets) > 1:
                                print(f"📊 [排序] 共 {len(valid_targets)} 個目標，選擇 Z 最高者: Z={pos[2]*1000:.0f}mm")
                            
                            target_data = {
                                "position": pos,
                                "label": first_target["label"],
                                "confidence": first_target["confidence"],
                                "track_id": first_target["track_id"],
                                "all_detections": all_detections
                            }
                            
                            if not target_queue.full():
                                while not target_queue.empty():
                                    try:
                                        target_queue.get_nowait()
                                    except:
                                        break
                                target_queue.put(target_data)
                                print(f"🎯 [YOLO-World] ID#{first_target['track_id']} {first_target['label']} ({first_target['confidence']:.2f})")
                                print(f"   相機座標(mm): X={pos_cam[0]*1000:.0f} Y={pos_cam[1]*1000:.0f} Z={pos_cam[2]*1000:.0f}")
                                print(f"   基座座標(mm): X={pos[0]*1000:.0f} Y={pos[1]*1000:.0f} Z={pos[2]*1000:.0f}")
                                if settings:
                                    print(f"   動態偏移(mm): Cam=({cam_tcp_offset_x*1000:.0f},{cam_tcp_offset_y*1000:.0f},{cam_tcp_offset_z*1000:.0f}) Base=({base_off_x*1000:.0f},{base_off_y*1000:.0f},{base_off_z*1000:.0f})")
                        else:
                            # 沒有 egg/fruit/ball，但可能有 cup/container
                            # 仍然把 all_detections 放入 queue，讓 SCANNING_CONTAINER 使用
                            target_data = {
                                "position": None,  # 沒有主要抓取目標
                                "label": None,
                                "confidence": 0,
                                "track_id": -1,
                                "all_detections": all_detections
                            }
                            
                            if not target_queue.full():
                                while not target_queue.empty():
                                    try:
                                        target_queue.get_nowait()
                                    except:
                                        break
                                target_queue.put(target_data)
                                # 顯示偵測到的容器
                                container_count = sum(1 for d in all_detections if "cup" in d["label"].lower() or "black circle" in d["label"].lower())
                                if container_count > 0:
                                    print(f"📦 [YOLO-World] 偵測到 {container_count} 個容器 (無抓取目標)")
                else:
                    # 不偵測時，只更新視訊畫面 (用空 query 不會有偵測結果)
                    detector.detect(text_queries="", visualize=True)
                    if time.time() % 2.0 < 0.1: # 每2秒檢查一次是否處於空閒
                        # print("💤 Idle loop (Trigger=0)")
                        pass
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
    phase1_check_count = 0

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
        SCANNING = "scanning"     # 尋找第一個物體 (粗略 XY)
        OVERHEAD_DETECT = "overhead_detect"   # 🆕 移動到物體正上方後重新偵測 (精確 Z)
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
                
                # ===== 全局抓取失敗補償 (不分座標) =====
                if not hasattr(main, 'consecutive_failures'):
                    main.consecutive_failures = 0
                    main.DEPTH_COMPENSATION_STEP = 0.02  # 每次失敗多往下 20mm
                    main.MAX_COMPENSATION_COUNT = 2      # 最多補償 2 次，之後歸零
                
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
                            if z_value_mm > 400 or z_value_mm < -400:  # 超出合理範圍
                                print(f"⚠️ 跳過離群值: Z={z_value_mm:.0f}mm 超出合理範圍 (-400mm ~ 0mm)")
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
                                
                                # ===== 全局連續失敗補償 =====
                                if hasattr(main, 'consecutive_failures') and main.consecutive_failures > 0:
                                    depth_compensation = main.consecutive_failures * main.DEPTH_COMPENSATION_STEP
                                    
                                    # 限制最大補償次數
                                    if main.consecutive_failures > main.MAX_COMPENSATION_COUNT:
                                        print(f"🔄 [失敗補償] 已連續失敗 {main.consecutive_failures} 次 (超過上限 {main.MAX_COMPENSATION_COUNT})，重置計數！")
                                        main.consecutive_failures = 0
                                        depth_compensation = 0.0
                                    else:
                                        target_pos[2] -= depth_compensation
                                        print(f"📉 [失敗補償] 連續失敗 {main.consecutive_failures} 次，全域補償 Z -{depth_compensation*1000:.0f}mm")
                                        print(f"   → 目標 Z 從 {(target_pos[2]+depth_compensation)*1000:.0f}mm 調整為 {target_pos[2]*1000:.0f}mm")
                                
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
                                
                                # ===== 🧪 兩階段移動實驗 =====
                                # 第一階段：先移動到 Z+100mm（比 approach_pos 更高）
                                # 第二階段：使用保存的偵測結果移動到原始 approach_pos
                                
                                # 保存原始偵測結果供第二階段使用
                                main.saved_approach_pos = approach_pos.copy()
                                main.saved_target_orientation = target_orientation.copy()
                                main.saved_target_pos = target_pos.copy()
                                main.approach_phase = 1  # 標記為第一階段
                                
                                # 第一階段目標：Z 再抬高 300mm (不偏移 X 軸)
                                phase1_pos = approach_pos.copy()
                                # phase1_pos[0] -= 0.050  # 取消 X 軸偏移，避免跑出視野
                                phase1_pos[2] += 0.300  # Z 軸抬高 300mm
                                
                                target_cube.set_world_pose(
                                    position=phase1_pos,
                                    orientation=target_orientation
                                )
                                
                                print(f"")
                                print(f"============ 🧪 兩步偵測 ============")
                                print(f"📸 初次偵測結果: X={target_pos[0]*1000:.0f}mm Y={target_pos[1]*1000:.0f}mm Z={target_pos[2]*1000:.0f}mm")
                                print(f"[Phase 1] 目標: X={phase1_pos[0]*1000:.0f}mm Y={phase1_pos[1]*1000:.0f}mm Z={phase1_pos[2]*1000:.0f}mm (Z+300mm)")
                                print(f"   → 到達後將重新偵測以獲得精確座標")
                                print(f"======================================")
                                print(f"")
                                
                                print(f"🎯 [MotionGen] Phase 1: Moving to overhead position (X-50mm, Z+200mm)...")
                                current_state = State.APPROACH
                                cmd_plan = None
                                past_target_pos = None
                            else:
                                print(f"⚠️ 有效樣本不足 ({len(valid_samples)}/2)，重新收集")
                                main.detection_samples = []
                    except:
                        pass  # Queue 為空，繼續掃描
            
            # ===== 以下是 OVERHEAD_DETECT 兩步偵測代碼（已禁用，因為 MotionGen 會導致姿態翻轉）=====
            # elif current_state == State.OVERHEAD_DETECT:
            #     cube_position, cube_orientation = target_cube.get_world_pose()
            #     
            #     # 第一步：規劃並執行移動到正上方
            #     if cmd_plan is None and not getattr(main, 'overhead_motion_done', False):
            #         print(f"📍 Planning motion to OVERHEAD position...")
            #         print(f"   [MotionGen] Target(mm)=[{cube_position[0]*1000:.0f}, {cube_position[1]*1000:.0f}, {cube_position[2]*1000:.0f}]")
            #         
            #         cu_js = JointState(
            #             position=tensor_args.to_device(sim_js.positions),
            #             velocity=tensor_args.to_device(sim_js.velocities) * 0.0,
            #             acceleration=tensor_args.to_device(sim_js.velocities) * 0.0,
            #             jerk=tensor_args.to_device(sim_js.velocities) * 0.0,
            #         )
            #         
            #         # 🔑 使用保存的姿態（和 SCANNING 結束時完全相同的四元數）
            #         if hasattr(main, 'saved_target_orientation') and main.saved_target_orientation is not None:
            #             overhead_quat = main.saved_target_orientation[[1, 2, 3, 0]]
            #             print(f"   [MotionGen] Using SAVED orientation (consistent with SCANNING)")
            #         else:
            #             print(f"⚠️ No saved orientation, using default")
            #             overhead_quat = np.array([0.7071, 0, 0.7071, 0])
            #         
            #         ik_goal = Pose(
            #             position=tensor_args.to_device(cube_position),
            #             quaternion=tensor_args.to_device(overhead_quat)
            #         )
            #         plan_config = MotionGenPlanConfig(enable_graph=False)
            #         result = motion_gen.plan_single(cu_js.unsqueeze(0), ik_goal, plan_config)
            #         
            #         if result.success.item():
            #             print(f"✅ Overhead approach plan found")
            #             cmd_plan = result.get_interpolated_plan()
            #             cmd_plan = motion_gen.get_full_js(cmd_plan)
            #             idx_list = [robot.get_dof_index(x) for x in robot.dof_names if x in cmd_plan.joint_names]
            #             cmd_plan = cmd_plan.get_ordered_joint_state(robot.dof_names)
            #             cmd_idx = 0
            #         else:
            #             print("❌ Overhead approach failed, falling back to direct APPROACH")
            #             current_state = State.APPROACH
            #             cmd_plan = None
            #     
            #     # 執行移動
            #     if cmd_plan is not None and cmd_idx < len(cmd_plan.position):
            #         cmd_state = cmd_plan[cmd_idx]
            #         art_action = ArticulationAction(
            #             cmd_state.position.cpu().numpy(),
            #             joint_indices=idx_list
            #         )
            #         articulation_controller.apply_action(art_action)
            #         if sql_conn is not None:
            #             update_robot_joints(sql_conn, cmd_state.position.cpu().numpy())
            #         cmd_idx += 1
            #     elif cmd_plan is not None and not getattr(main, 'overhead_motion_done', False):
            #         print("✅ Reached OVERHEAD position!")
            #         main.overhead_motion_done = True
            #         main.overhead_arm_settled = False
            #         main.overhead_last_pos = None
            #         main.overhead_stable_count = 0
            #         main.overhead_detect_samples = []
            #         cmd_plan = None
            #     
            #     # 第二步：等待手臂穩定後重新偵測
            #     if getattr(main, 'overhead_motion_done', False):
            #         # 等待穩定
            #         if not getattr(main, 'overhead_arm_settled', False) and sql_conn is not None:
            #             try:
            #                 cursor = sql_conn.cursor()
            #                 cursor.execute("SELECT X, Y, Z FROM Coord_Status")
            #                 row = cursor.fetchone()
            #                 if row:
            #                     current_pos = np.array([float(x) for x in row])
            #                     
            #                     if main.overhead_last_pos is not None:
            #                         pos_diff = np.linalg.norm(current_pos - main.overhead_last_pos)
            #                         
            #                         if pos_diff < 3:
            #                             main.overhead_stable_count += 1
            #                             if main.overhead_stable_count >= 5:
            #                                 main.overhead_arm_settled = True
            #                                 print(f"✅ [精確偵測] 手臂穩定 @ Z={current_pos[2]:.0f}mm，開始精確 Z 偵測...")
            #                         else:
            #                             main.overhead_stable_count = 0
            #                     
            #                     main.overhead_last_pos = current_pos
            #             except Exception as e:
            #                 main.overhead_arm_settled = True
            #         
            #         # 手臂穩定後觸發偵測
            #         if getattr(main, 'overhead_arm_settled', False):
            #             detect_trigger.value = 1
            #             
            #             # 收集偵測結果
            #             try:
            #                 target_data = target_queue.get_nowait()
            #                 if target_data.get("position") is not None:
            #                     overhead_pos = np.array(target_data["position"])
            #                     
            #                     # 過濾無效值
            #                     if not np.any(np.isnan(overhead_pos)):
            #                         main.overhead_detect_samples.append(overhead_pos)
            #                         print(f"📸 [精確偵測 #{len(main.overhead_detect_samples)}/3] Z={overhead_pos[2]*1000:.0f}mm")
            #                         
            #                         # 收集 3 次取平均
            #                         if len(main.overhead_detect_samples) >= 3:
            #                             samples_array = np.array(main.overhead_detect_samples)
            #                             accurate_pos = np.median(samples_array, axis=0)
            #                             
            #                             print(f"")
            #                             print(f"============ 精確 Z 偵測完成 ============")
            #                             print(f"📸 第二次偵測 (精確 Z): X={accurate_pos[0]*1000:.0f}mm Y={accurate_pos[1]*1000:.0f}mm Z={accurate_pos[2]*1000:.0f}mm")
            #                             print(f"   → 使用此精確座標進行抓取")
            #                             print(f"========================================")
            #                             print(f"")
            #                             
            #                             # 設定最終抓取目標
            #                             final_target = accurate_pos.copy()
            #                             
            #                             # 安全 Z 限制
            #                             from config import SAFE_Z_LIMIT, BASE_FRAME_OFFSET
            #                             base_offset_z = BASE_FRAME_OFFSET["offset_m"][2] if BASE_FRAME_OFFSET.get("enabled", False) else 0.0
            #                             fanuc_target_z = final_target[2] - base_offset_z
            #                             
            #                             if fanuc_target_z < SAFE_Z_LIMIT:
            #                                 print(f"⚠️ Z 安全限制: Fanuc Z={fanuc_target_z*1000:.0f}mm < {SAFE_Z_LIMIT*1000:.0f}mm")
            #                                 final_target[2] = SAFE_Z_LIMIT + base_offset_z
            #                             
            #                             # 抬高接近
            #                             approach_pos = final_target.copy()
            #                             approach_pos[2] += settings["operation"]["approach_height_offset"]
            #                             
            #                             # 設定固定姿態
            #                             try:
            #                                 fixed_joints_rad = np.radians([0, 0, 0, 0, -90, 0])
            #                                 fixed_js = JointState(
            #                                     position=tensor_args.to_device(fixed_joints_rad),
            #                                     joint_names=motion_gen.kinematics.joint_names
            #                                 )
            #                                 fk_result = motion_gen.kinematics.get_state(fixed_js.position)
            #                                 target_orientation = fk_result.ee_quaternion[0].cpu().numpy()
            #                             except:
            #                                 target_orientation = np.array([0, 1, 0, 0])
            #                             
            #                             target_cube.set_world_pose(
            #                                 position=approach_pos,
            #                                 orientation=target_orientation
            #                             )
            #                             
            #                             # 儲存最終目標位置
            #                             main.target_cube_position = final_target.copy()
            #                             
            #                             # 清理並切換狀態
            #                             detect_trigger.value = 0
            #                             main.overhead_motion_done = False
            #                             main.overhead_detect_samples = []
            #                             
            #                             print(f"🎯 [MotionGen] Proceeding to APPROACH with accurate coordinates")
            #                             current_state = State.APPROACH
            #                             cmd_plan = None
            #                             past_target_pos = None
            #             except:
            #                 pass  # Queue 為空
            # ===== OVERHEAD_DETECT 代碼結束 =====
            
            elif current_state == State.APPROACH:
                cube_position, cube_orientation = target_cube.get_world_pose()
                
                # 🔑 如果在等待 Phase 1 真實機器人到達，執行等待邏輯
                if hasattr(main, 'approach_phase') and main.approach_phase == "wait_phase1":
                    if sql_conn is not None:
                        try:
                            cursor = sql_conn.cursor()
                            cursor.execute("SELECT X, Y, Z FROM Coord_Status")
                            row = cursor.fetchone()
                            if row:
                                current_pos = np.array([float(x) for x in row])
                                dist_to_phase1 = np.linalg.norm(current_pos[:3] - main.phase1_fanuc_target[:3])
                                
                                # 穩定性檢查
                                if main.phase1_last_pos is not None:
                                    pos_diff = np.linalg.norm(current_pos - main.phase1_last_pos)
                                    if pos_diff < 3 and dist_to_phase1 < 50:  # 穩定且接近目標 (放寬到100mm)
                                        main.phase1_stable_count += 1
                                    else:
                                        main.phase1_stable_count = 0
                                
                                if main.phase1_stable_count % 10 == 0:
                                    print(f"   [Phase 1 等待] 距離={dist_to_phase1:.0f}mm, 穩定計數={main.phase1_stable_count}")
                                    phase1_check_count += 1

                                main.phase1_last_pos = current_pos

                                if phase1_check_count > 80:
                                    print(f"⚠️ [Phase 1] 等待機器人穩定超時！使用初次偵測結果...")
                                    phase1_check_count = 0
                                    
                                    # 使用初次偵測結果，而非空跳到 Phase 2
                                    if hasattr(main, 'saved_approach_pos') and main.saved_approach_pos is not None:
                                        target_cube.set_world_pose(
                                            position=main.saved_approach_pos,
                                            orientation=main.saved_target_orientation
                                        )
                                        main.target_cube_position = main.saved_target_pos.copy() if hasattr(main, 'saved_target_pos') else main.saved_approach_pos.copy()
                                    
                                    main.approach_phase = 2
                                    main.phase1_redetect_started = False
                                    cmd_plan = None
                                    past_target_pos = None

                                # 穩定且接近目標，立即開始重新偵測

                                if main.phase1_stable_count >= 3:  # 只需 1 幀就開始偵測
                                    # 檢查是否已經開始重新偵測
                                    if not hasattr(main, 'phase1_redetect_started') or not main.phase1_redetect_started:
                                        print(f"✅ [Phase 1] 真實機器人已到達！等待相機穩定...")
                                        
                                        # ===== 等待 1 秒讓相機影像穩定 =====
                                        time.sleep(1.0)
                                        print(f"✅ [Phase 1] 相機穩定，開始精確偵測...")
                                        
                                        main.phase1_redetect_started = True
                                        main.phase1_detect_samples = []
                                        main.phase1_redetect_timeout = 0
                                    
                                    # 強制每幀都設置，防止被其他地方重置
                                    detect_trigger.value = 2  # 觸發偵測（值=2表示二次偵測）
                                    
                                    # 超時計數
                                    main.phase1_redetect_timeout += 1
                                    
                                    # 每 30 幀顯示狀態
                                    if main.phase1_redetect_timeout % 30 == 0:
                                        print(f"   [精確偵測等待] 已收集 {len(main.phase1_detect_samples)}/3 樣本, 超時計數={main.phase1_redetect_timeout}")
                                    
                                    # 超時處理（60 幀 ≈ 2秒）
                                    if main.phase1_redetect_timeout > 60:
                                        print(f"⚠️ [Phase 1] 精確偵測超時！使用初次偵測結果繼續...")
                                        detect_trigger.value = 0
                                        
                                        # 使用初次偵測的結果
                                        target_cube.set_world_pose(
                                            position=main.saved_approach_pos,
                                            orientation=main.saved_target_orientation
                                        )
                                        
                                        main.phase1_redetect_started = False
                                        main.phase1_detect_samples = []
                                        main.approach_phase = 2
                                        cmd_plan = None
                                        past_target_pos = None
                                    else:
                                        # 收集偵測結果
                                        try:
                                            target_data = target_queue.get_nowait()
                                            if target_data.get("position") is not None:
                                                redetect_pos = np.array(target_data["position"])
                                                
                                                if not np.any(np.isnan(redetect_pos)):
                                                    print(f"📸 [精確偵測 #1] X={redetect_pos[0]*1000:.0f}mm Y={redetect_pos[1]*1000:.0f}mm Z={redetect_pos[2]*1000:.0f}mm")
                                                    
                                                    # 直接使用這個結果（不再等待 3 次）
                                                    accurate_pos = redetect_pos.copy()
                                                    
                                                    print(f"")
                                                    print(f"============ 精確偵測完成 ============")
                                                    print(f"📸 精確座標: X={accurate_pos[0]*1000:.0f}mm Y={accurate_pos[1]*1000:.0f}mm Z={accurate_pos[2]*1000:.0f}mm")
                                                    print(f"======================================")
                                                    print(f"")
                                                    
                                                    # 停止偵測
                                                    detect_trigger.value = 0
                                                    
                                                    # 安全 Z 限制 (防止撞桌子)
                                                    min_safe_z = settings["safety"]["desktop_height_limit"] + settings["calibration"]["base_offset_z"]
                                                    
                                                    if accurate_pos[2] < min_safe_z:
                                                        print(f"⚠️ [抓取 Phase 2] Z 安全限制觸發: {accurate_pos[2]*1000:.0f}mm < {min_safe_z*1000:.0f}mm")
                                                        accurate_pos[2] = min_safe_z
                                                        print(f"   → 截斷到安全 Z={accurate_pos[2]*1000:.0f}mm")
                                                    
                                                    # 計算 Phase 2 目標（抬高後的接近位置）
                                                    new_approach_pos = accurate_pos.copy()
                                                    new_approach_pos[2] += settings["operation"]["approach_height_offset"]
                                                    
                                                    # 設定 Phase 2 目標（使用精確偵測結果！）
                                                    target_cube.set_world_pose(
                                                        position=new_approach_pos,
                                                        orientation=main.saved_target_orientation
                                                    )
                                                    
                                                    # 保存最終目標位置（用於 AT_TARGET 距離檢查）
                                                    main.target_cube_position = accurate_pos.copy()
                                                    
                                                    print(f"")
                                                    print(f"============ 🧪 Phase 2 開始 (使用精確座標) ============")
                                                    print(f"[Phase 2] 目標: X={new_approach_pos[0]*1000:.0f}mm Y={new_approach_pos[1]*1000:.0f}mm Z={new_approach_pos[2]*1000:.0f}mm")
                                                    print(f"======================================================")
                                                    print(f"")
                                                    
                                                    # 清理狀態
                                                    main.phase1_redetect_started = False
                                                    main.phase1_detect_samples = []
                                                    
                                                    main.approach_phase = 2
                                                    cmd_plan = None
                                                    past_target_pos = None
                                        except:
                                            pass  # Queue 為空，繼續等待
                        except Exception as e:
                            print(f"⚠️ Phase 1 等待失敗: {e}")
                            main.approach_phase = 2  # 跳過等待
                            cmd_plan = None
                            past_target_pos = None
                elif cmd_plan is None or past_target_pos is None:
                    # ========== 安全 Z 限制 (基於真實 Fanuc 座標) ==========
                    # 1. 取得當前 Base Offset (0.245)
                    active_base_offset_z = settings["calibration"]["base_offset_z"]
                    
                    # 2. 計算目標在 Fanuc 座標系的高度 (例如: 1mm - 245mm = -244mm)
                    fanuc_target_z_mm = (cube_position[2] * 1000) - (active_base_offset_z * 1000)
                    
                    # 3. 取得安全底限 (例如: -190mm)
                    desktop_limit_mm = settings["safety"]["desktop_height_limit"] * 1000
                    
                    # 4. 檢查並截斷
                    if fanuc_target_z_mm < desktop_limit_mm:
                        print(f"⚠️ [抓取 MotionGen] Z 安全限制觸發 (Fanuc Frame): {fanuc_target_z_mm:.0f}mm < {desktop_limit_mm:.0f}mm")
                        
                        # 強制設為安全底限
                        fanuc_target_z_mm = desktop_limit_mm
                        
                        # 5. 轉回 MotionGen 座標 (例如: -190 + 245 = 55mm)
                        cube_position[2] = (fanuc_target_z_mm + (active_base_offset_z * 1000)) / 1000.0
                        print(f"   → 修正後 MotionGen Z={cube_position[2]*1000:.0f}mm (Fanuc {fanuc_target_z_mm:.0f}mm)")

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
                    print(f"📝 [Debug] Saved past_target_pos: Z={past_target_pos[2]*1000:.0f}mm")
                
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
                    
                    # 🧪 兩階段實驗：檢查是否需要進入 Phase 2
                    if hasattr(main, 'approach_phase') and main.approach_phase == 1:
                        print("🧪 [Phase 1 完成] 等待真實機器人到達...")
                        
                        # 🔑 Phase 1 完成後，需要等待真實機器人到達，才開始 Phase 2
                        main.approach_phase = "wait_phase1"  # 標記為等待狀態
                        main.phase1_wait_start = time.time() if 'time' in dir() else 0
                        main.phase1_stable_count = 0
                        main.phase1_last_pos = None
                        
                        # 計算 Phase 1 的 Fanuc 目標位置（用於距離檢查）
                        active_base_offset_z = 0.0
                        if settings and settings.get("calibration", {}).get("base_offset_z", 0) != 0:
                            active_base_offset_z = settings["calibration"].get("base_offset_z", 0.0)
                        elif BASE_FRAME_OFFSET.get("enabled", False):
                            active_base_offset_z = BASE_FRAME_OFFSET["offset_m"][2]
                        
                        active_base_offset_x = settings["calibration"].get("base_offset_x", 0.0) if settings else 0.0
                        active_base_offset_y = settings["calibration"].get("base_offset_y", 0.0) if settings else 0.0
                        active_base_offset = np.array([active_base_offset_x, active_base_offset_y, active_base_offset_z]) * 1000
                        
                        # Phase 1 目標 = cube_position (即 phase1_pos)
                        main.phase1_fanuc_target = (cube_position * 1000) - active_base_offset
                        print(f"   Phase 1 Fanuc 目標: X={main.phase1_fanuc_target[0]:.0f} Y={main.phase1_fanuc_target[1]:.0f} Z={main.phase1_fanuc_target[2]:.0f}")
                        
                        cmd_plan = None
                        # 保持在 APPROACH 狀態，wait_phase1 邏輯在上方處理
                    
                    else:
                        # Phase 2 完成或單次模式，進入 AT_TARGET
                        print("⏳ 等待實際手臂到達...")
                        
                        # 清理 Phase 標記
                        if hasattr(main, 'approach_phase'):
                            delattr(main, 'approach_phase')
                        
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
                            
                            # 🔑 新增: 調試輸出 (每5幀)
                            if at_target_counter % 5 == 0:
                                print(f"[SQL穩定檢查] 當前位置: X={current_pos[0]:.0f} Y={current_pos[1]:.0f} Z={current_pos[2]:.0f}mm")
                            
                            if main.last_sql_pos is not None:
                                # 計算位置變化量
                                pos_diff = np.linalg.norm(current_pos - main.last_sql_pos)
                                
                                # 🔑 計算與目標的距離
                                # 需要將 MotionGen 目標 (URDF Frame) 轉回 Fanuc Frame
                                # (使用 robot_settings 中生效的 base_offset)
                                
                                # 獲取當前有效的 base_offset_z
                                active_base_offset_z = 0.0
                                if settings and settings.get("calibration", {}).get("base_offset_z", 0) != 0:
                                    active_base_offset_z = settings["calibration"].get("base_offset_z", 0.0)
                                elif BASE_FRAME_OFFSET.get("enabled", False):
                                    active_base_offset_z = BASE_FRAME_OFFSET["offset_m"][2]
                                
                                # X/Y offset 也要考慮 (雖然通常是 0 或很小)
                                active_base_offset_x = 0.0
                                active_base_offset_y = 0.0
                                if settings:
                                    active_base_offset_x = settings["calibration"].get("base_offset_x", 0.0)
                                    active_base_offset_y = settings["calibration"].get("base_offset_y", 0.0)
                                
                                active_base_offset = np.array([active_base_offset_x, active_base_offset_y, active_base_offset_z]) * 1000
                                
                                # fanuc_target = motiongen_target (mm) - base_offset (mm)
                                fanuc_target_pos_check = (main.target_cube_position * 1000) - active_base_offset
                                
                                # 計算目前位置與目標的距離
                                dist_to_target = np.linalg.norm(current_pos[:3] - fanuc_target_pos_check[:3])
                                
                                # 顯示調試信息
                                if at_target_counter % 5 == 0:
                                    print(f"[距離檢查] 目標: {fanuc_target_pos_check[0]:.0f},{fanuc_target_pos_check[1]:.0f},{fanuc_target_pos_check[2]:.0f}")
                                    print(f"           距離: {dist_to_target:.1f}mm (閾值: 80mm)")

                                # 判定條件: 速度穩定 (<3mm) AND 距離夠近 (<80mm)
                                if pos_diff < 3 and dist_to_target < 80:
                                    main.stable_count += 1
                                    # 🔑 新增: 調試輸出 (每5幀)
                                    if at_target_counter % 5 == 0:
                                        print(f"[SQL穩定檢查] 位移={pos_diff:.1f}mm, 穩定計數={main.stable_count}")
                                        
                                    if main.stable_count >= 5:  # 連續 5 次穩定才開始抓取
                                        main.arm_settled = True
                                        main.settled_counter = 0  # 🔑 關鍵修復：穩定後才開始計數
                                        print(f"✅ [AT_TARGET] 手臂已穩定且到達目標 (距離={dist_to_target:.1f}mm)")
                                        
                                        # (原本的 print 區塊保留...)
                                        motiongen_pos = main.target_cube_position * 1000
                                        # Use the active offset we calculated above for consistency in logging
                                        fanuc_pos = fanuc_target_pos_check 
                                        
                                        print(f"")
                                        print(f"============ 到點座標比對 (穩定後) ============")
                                        print(f"[MotionGen目標] X={motiongen_pos[0]:.0f}mm Y={motiongen_pos[1]:.0f}mm Z={motiongen_pos[2]:.0f}mm")
                                        print(f"[回推Fanuc]     X={fanuc_pos[0]:.0f}mm Y={fanuc_pos[1]:.0f}mm Z={fanuc_pos[2]:.0f}mm")
                                        print(f"[實際SQL穩定]   X={current_pos[0]:.0f}mm Y={current_pos[1]:.0f}mm Z={current_pos[2]:.0f}mm")
                                        # ... 剩下的 print 保留 ...
                                elif pos_diff < 3:
                                    # 穩定但未到達
                                    main.stable_count = 0 
                                    if at_target_counter % 10 == 0:
                                        print(f"⏳ 手臂穩定但尚未到達目標 (距離={dist_to_target:.1f}mm > 20mm)...")
                                else:
                                    # 不穩定
                                    main.stable_count = 0
                                    if at_target_counter % 10 == 0:
                                        print(f"⏳ 等待手臂穩定... 位移={pos_diff:.1f}mm")
                            
                            main.last_sql_pos = current_pos
                    except Exception as e:
                        print(f"❌ [AT_TARGET] SQL查詢失敗: {e}")
                        import traceback
                        traceback.print_exc()
                        # 不要立即設為 settled,讓超時邏輯處理
                        # main.arm_settled = True  # 移除!
                
                # 超時強制繼續
                if at_target_counter > 150 and not main.arm_settled:  # 5秒超時
                    print(f"⚠️ [AT_TARGET] 等待手臂穩定超時 ({at_target_counter}幀)")
                    print(f"   最後SQL位置: {main.last_sql_pos if hasattr(main, 'last_sql_pos') else 'N/A'}")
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
                elif main.arm_settled and main.settled_counter >= 1:  # 穩定後立即執行
                    if not hasattr(main, 'grasp_started') or not main.grasp_started:
                        print("🔒 Attempting grasp...")
                        if gripper:
                            gripper.grasp()
                        else:
                            print("🔒 (Simulated) Grasping...")
                        main.grasp_started = True
                        main.grasp_started = True
                        main.grasp_start_time = time.time()  # 記錄開始抓取的時間點 (改為時間)
                
                # ===== 等待夾爪動作完成後才讀取狀態 =====
                if main.arm_settled and hasattr(main, 'grasp_started') and main.grasp_started:
                    # 等待夾爪完成動作（2.0 秒）
                    if time.time() - main.grasp_start_time > 2.0:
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
                            
                            # ===== 清除此位置的失敗記錄（抓取成功了）=====
                            # ===== 全局失敗補償邏輯 =====
                            if hasattr(main, 'consecutive_failures'):
                                main.consecutive_failures = 0
                                print(f"✅ [失敗補償] 抓取成功，連續失敗次數歸零")
                            
                            current_state = State.MOVE_TO_INTERMEDIATE
                            cmd_plan = None
                            past_target_pos = None
                        else:
                            print("❌ Grasp failed (empty). Returning home...")
                            if gripper: gripper.release()
                            
                            # ===== 全局失敗補償邏輯 =====
                            if hasattr(main, 'consecutive_failures'):
                                main.consecutive_failures += 1
                                print(f"❌ [失敗補償] 抓取失敗！連續失敗次數: {main.consecutive_failures}")
                                if main.consecutive_failures <= main.MAX_COMPENSATION_COUNT:
                                    print(f"📉 下次抓取將應用 Z 軸補償: -{main.consecutive_failures * main.DEPTH_COMPENSATION_STEP * 1000:.0f}mm")
                            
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
                    
                    # 從 robot_settings.json 讀取中繼點座標 (Fanuc World Frame, mm)
                    # 如果沒有設定，使用預設值
                    default_intermediate = [717.0, 412.0, 196.0]
                    intermediate_mm = settings["operation"].get("intermediate_position_mm", default_intermediate)
                    if intermediate_mm is None or (isinstance(intermediate_mm, list) and all(v == 0 for v in intermediate_mm)):
                        print(f"⚠️ intermediate_position_mm is invalid/zero, using default: {default_intermediate}")
                        intermediate_mm = default_intermediate
                    intermediate_fanuc = np.array(intermediate_mm) / 1000.0  # 轉換為米
                    
                    print(f"   中繼點 (Fanuc): X={intermediate_mm[0]:.1f}mm Y={intermediate_mm[1]:.1f}mm Z={intermediate_mm[2]:.1f}mm")
                    
                    # 轉換回 MotionGen (Base Link) Frame
                    if BASE_FRAME_OFFSET["enabled"]:
                        offset = np.array(BASE_FRAME_OFFSET["offset_m"])
                        intermediate_pos = intermediate_fanuc + offset
                        print(f"   Applying Base Offset: Fanuc {intermediate_fanuc} + Offset {offset} = {intermediate_pos}")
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
                            
                            # 判斷是否為容器
                            is_container = "black circle" in lbl or "cup" in lbl
                            
                            # 過濾 NaN (對於容器，我們需要有效的 3D 座標作為目標)
                            # 對於障礙物 (others)，我們允許無效深度 (NaN)，因為只要 2D 重疊就算佔用
                            if is_container:
                                if any(np.isnan(p) for p in pos):
                                     continue
                                containers.append(det)
                            elif "egg" in lbl or "fruit" in lbl or "ball" in lbl:
                                # 即使深度無效，也加入障礙物列表
                                others.append(det)
                        
                        print(f"📊 [容器分析] 找到 {len(containers)} 個容器, {len(others)} 個其他物體")
                        
                        # 找空的容器
                        empty_container = None
                        
                        # ===== [深度高度分析] 找出基準高度 (假設最低的容器是空的) =====
                        if len(containers) > 0:
                            min_z = min(c["position"][2] for c in containers)
                            OCCUPANCY_HEIGHT_THRESHOLD = 0.02  # 20mm 門檻
                            print(f"📏 [深度分析] 基準 Z={min_z*1000:.1f}mm (最低容器)")
                        else:
                            min_z = 0.0
                            OCCUPANCY_HEIGHT_THRESHOLD = 0.02

                        for container in containers:
                            container_pos_2d = np.array(container["position"][:2])  # 只用 X, Y
                            container_z = container["position"][2]
                            is_empty = True
                            
                            #--- 檢查 1: YOLO 物體標籤重疊 ---
                            for other in others:
                                other_pos = np.array(other["position"][:2])
                                other_z = other["position"][2]
                                
                                # 檢查是否包含無效深度 (NaN)
                                has_invalid_depth = np.isnan(other_z)
                                
                                # 方法 1: 3D 座標距離檢查 (僅當深度有效時)
                                if not has_invalid_depth:
                                    distance = np.linalg.norm(container_pos_2d - other_pos)
                                    if distance < OVERLAP_THRESHOLD_M:
                                        print(f"   ⚠️ 容器 @ ({container_pos_2d[0]*1000:.0f}, {container_pos_2d[1]*1000:.0f}) 已被佔用 [物體標籤-3D距離] (距離 {other['label']}: {distance*1000:.0f}mm)")
                                        is_empty = False
                                        break
                                
                                # 方法 2: Bounding Box 重疊檢查 (最嚴格)
                                container_bbox = container.get("bbox")
                                other_bbox = other.get("bbox")
                                if container_bbox is not None and other_bbox is not None:
                                    cx1, cy1, cx2, cy2 = container_bbox
                                    ox1, oy1, ox2, oy2 = other_bbox
                                    other_center_x = (ox1 + ox2) / 2
                                    other_center_y = (oy1 + oy2) / 2
                                    
                                    # 檢查中心點是否在容器 BBox 內
                                    if cx1 <= other_center_x <= cx2 and cy1 <= other_center_y <= cy2:
                                        # 如果是嚴格模式，只要重疊就算佔用
                                        # 只有在兩者都有深度且高度差非常小的時候才過濾 (防止桌面反光誤判)
                                        # 但如果深度無效 (NaN)，直接視為佔用
                                        
                                        if has_invalid_depth:
                                            print(f"   ⚠️ 容器 @ ({container_pos_2d[0]*1000:.0f}, {container_pos_2d[1]*1000:.0f}) 已被佔用 [2D重疊+深度無效] ({other['label']})")
                                            is_empty = False
                                            break
                                        else:
                                            # [深度驗證] 檢查這是真的蛋還是杯底反光？
                                            z_diff = (other_z - container_z) * 1000
                                            
                                            # 如果高度差非常小 (<20mm)，可能是杯底反光，可以選擇過濾
                                            # 但用戶要求: "只要偵測與容器重疊就略過"，所以這裡我們註解掉過濾邏輯，或者設得非常低
                                            # 這裡保留一個極小的過濾值 (例如 5mm)，僅過濾完全貼合杯底的情況
                                            
                                            # if z_diff < 5.0: 
                                            #    print(f"   🛡️ [誤判過濾] 容器內偵測到 {other['label']} 但高度過低 (+{z_diff:.1f}mm)，視為空杯底")
                                            # else:
                                            
                                            print(f"   ⚠️ 容器 @ ({container_pos_2d[0]*1000:.0f}, {container_pos_2d[1]*1000:.0f}) 已被佔用 [2D重疊+深度有效] ({other['label']} 高出杯底 {z_diff:.1f}mm)")
                                            is_empty = False
                                            break
                            
                            #--- 檢查 2: 高度檢查 (如果 YOLO 沒標到球，看高度也知道) ---
                            if is_empty:
                                # A. 相對高度檢查 (跟視野內其他杯子比)
                                if len(containers) > 1 and (container_z > min_z + OCCUPANCY_HEIGHT_THRESHOLD):
                                    height_diff = (container_z - min_z) * 1000
                                    print(f"   ⚠️ 容器 @ ({container_pos_2d[0]*1000:.0f}, {container_pos_2d[1]*1000:.0f}) 已被佔用 [相對高度] (比基準高出 {height_diff:.1f}mm)")
                                    is_empty = False
                                
                                
                                # --- 檢查 3: 歷史放置記憶 (防止重複放同一個杯子) ---
                                if is_empty:
                                    for occupied_pos in main.occupied_containers:
                                        dist_to_occupied = np.linalg.norm(container_pos_2d - occupied_pos[:2])
                                        if dist_to_occupied < 0.050:  # 50mm 內視為同一個杯子
                                            print(f"   ⚠️ 歷史記憶: 距離上次放置點僅 {dist_to_occupied*1000:.1f}mm，視為已佔用")
                                            is_empty = False
                                            break
                            
                            if is_empty:
                                empty_container = container
                                print(f"   ✅ [通過檢查] 空容器 @ ({container_pos_2d[0]*1000:.0f}, {container_pos_2d[1]*1000:.0f}) Z={container_z*1000:.1f}mm")
                                break
                        
                        # 如果找到空容器，移動到該位置
                        if empty_container is not None:
                            target_pos = np.array(empty_container["position"])
                            label = empty_container["label"]
                            score = empty_container["confidence"]
                            
                            # ===== 應用容器放置偏移量 (修改: Phase 1 不加 offset，讓相機正對容器以減少畸變) =====
                            # container_offset = np.array([
                            #     settings["calibration"].get("container_offset_x", 0.0),
                            #     settings["calibration"].get("container_offset_y", 0.0),
                            #     settings["calibration"].get("container_offset_z", 0.0)
                            # ])
                            # target_pos = target_pos + container_offset
                            
                            print(f"🎯 [Empty Container Found] {label} ({score:.2f}) @ X={target_pos[0]*1000:.0f}mm Y={target_pos[1]*1000:.0f}mm Z={target_pos[2]*1000:.0f}mm")
                            # if np.any(container_offset != 0):
                            #     print(f"   📦 Container Offset: X={container_offset[0]*1000:.0f}mm Y={container_offset[1]*1000:.0f}mm Z={container_offset[2]*1000:.0f}mm")
                            
                            # 關閉偵測
                            detect_trigger.value = 0
                            main.container_scan_counter = 0
                            
                            # 容器上方接近高度 (從設定檔讀取)
                            approach_pos = target_pos.copy()
                            
                            # ===== 自動置中：讓相機中心對準容器 =====
                            # 相機在夾爪的 X 方向約 +121mm 處 (從 config.py hand-eye calibration)
                            # 所以 Phase 1 移動時，要往 X 負方向偏移，讓相機中心對準容器
                            # 注意：config.py CAMERA_TO_END_MATRIX[0][3] = -121.4mm
                            from config import CAMERA_TO_END_MATRIX as CONFIG_CAM_MATRIX
                            camera_tcp_offset_x = CONFIG_CAM_MATRIX[0][3] / 1000.0  # mm -> m, ~-0.121
                            approach_pos[0] += camera_tcp_offset_x  # 往相機方向偏移
                            print(f"📷 [Phase 1 置中] 相機偏移補償: X{camera_tcp_offset_x*1000:+.0f}mm")
                            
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
                            
                            # ===== 二步偵測：先移動到容器上方 Phase 1 =====
                            main.saved_container_pos = target_pos.copy()
                            main.saved_container_approach = approach_pos.copy()
                            main.saved_container_orientation = target_orientation.copy()
                            main.container_approach_phase = 1  # 標記為 Phase 1
                            main.container_phase1_last_pos = None  # 初始化 Phase 1 穩定性檢測
                            main.container_phase1_stable_count = 0
                            main.container_redetect_started = False
                            main.container_redetect_timeout = 0
                            
                            # Phase 1 目標：XY 不變，Z 抬高 300mm
                            phase1_pos = approach_pos.copy()
                            phase1_pos[2] += 0.150  # Z 軸抬高 150mm (從 300mm 減少以改善可達性)
                            
                            target_cube.set_world_pose(
                                position=phase1_pos,
                                orientation=target_orientation
                            )
                            
                            print(f"")
                            print(f"============ 🧹 二步放置偵測 ============")
                            print(f"📸 初次偵測結果: X={target_pos[0]*1000:.0f}mm Y={target_pos[1]*1000:.0f}mm")
                            print(f"[Phase 1] 目標: X={phase1_pos[0]*1000:.0f}mm Y={phase1_pos[1]*1000:.0f}mm Z={phase1_pos[2]*1000:.0f}mm (Z+150mm)")
                            print(f"   → 到達後將重新偵測容器位置")
                            print(f"=========================================")
                            print(f"")
                            
                            past_target_pos = phase1_pos  # 暂存目標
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
                # 如果正在等待 Phase 1 二次偵測，不要重新規劃
                container_waiting = hasattr(main, 'container_waiting_for_redetect') and main.container_waiting_for_redetect
                
                if cmd_plan is None and past_target_pos is not None and not container_waiting:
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
                    # ===== Phase 1/2 處理邏輯 =====
                    if hasattr(main, 'container_approach_phase') and main.container_approach_phase == 1:
                        # Phase 1 完成：到達上方，開始二次偵測
                        print("✅ [Phase 1] 到達容器上方！")
                        print("🔄 等待手臂穩定後開始二次偵測...")
                        
                        # 初始化二次偵測狀態
                        main.container_redetect_started = False
                        main.container_redetect_timeout = 0
                        main.container_phase1_stable_count = 0
                        main.container_phase1_last_pos = None
                        main.container_waiting_for_redetect = True  # 阻止重新規劃
                        main.container_pos_buffer = []  # 容器座標緩衝區 (5幀平均)
                        cmd_plan = None  # 清除計畫，等待二次偵測
                    elif hasattr(main, 'container_approach_phase') and main.container_approach_phase == 2:
                        # Phase 2 完成：到達放置位置
                        print("✅ Reached CONTAINER (Phase 2 - MotionGen)!")
                        print("⏳ 等待手臂穩定後再釋放...")
                        current_state = State.PLACE_OBJECT
                        cmd_plan = None
                        main.container_approach_phase = 0  # 重置
                        # 初始化穩定判斷
                        main.place_arm_settled = False
                        main.place_last_pos = None
                        main.place_stable_count = 0
                        main.place_counter = 0
                    else:
                        # 沒有啟用二步偵測時的原始邏輯
                        print("✅ Reached CONTAINER (MotionGen)!")
                        print("⏳ 等待手臂穩定後再釋放...")
                        current_state = State.PLACE_OBJECT
                        cmd_plan = None
                        # 初始化穩定判斷
                        main.place_arm_settled = False
                        main.place_last_pos = None
                        main.place_stable_count = 0
                        main.place_counter = 0
                
                # ===== Phase 1 二次偵測等待邏輯 =====
                if hasattr(main, 'container_approach_phase') and main.container_approach_phase == 1 and cmd_plan is None:
                    # 等待手臂穩定
                    if sql_conn is not None:
                        try:
                            cursor = sql_conn.cursor()
                            cursor.execute("SELECT X, Y, Z FROM Coord_Status")
                            row = cursor.fetchone()
                            if row:
                                current_pos = np.array([float(x) for x in row])
                                
                                if main.container_phase1_last_pos is not None:
                                    pos_diff = np.linalg.norm(current_pos - main.container_phase1_last_pos)
                                    if pos_diff < 3:  # 穩定
                                        main.container_phase1_stable_count += 1
                                    else:
                                        main.container_phase1_stable_count = 0
                                
                                main.container_phase1_last_pos = current_pos
                                
                                # 穩定後開始偵測
                                if main.container_phase1_stable_count >= 3:
                                    if not main.container_redetect_started:
                                        print(f"✅ [容器 Phase 1] 手臂已穩定，等待相機穩定...")
                                        
                                        # ===== 等待 1 秒讓相機影像穩定 =====
                                        time.sleep(1.0)
                                        print(f"✅ [容器 Phase 1] 相機穩定，開始精確偵測...")
                                        
                                        main.container_redetect_started = True
                                    
                                    # 強制觸發偵測
                                    detect_trigger.value = 2
                                    main.container_redetect_timeout += 1
                                    
                                    # 嘗試從 queue 獲取容器偵測
                                    try:
                                        target_data = target_queue.get_nowait()
                                        all_detections = target_data.get("all_detections", [target_data])
                                        
                                        # 1. 分類偵測結果
                                        containers = []
                                        others = []
                                        for det in all_detections:
                                            lbl = det.get("label", "").lower()
                                            pos = det["position"]
                                            
                                            # 分類
                                            if "cup" in lbl or "black circle" in lbl:
                                                # 容器必須有有效 3D 座標 (因為要放置)
                                                if not any(np.isnan(p) for p in pos):
                                                    containers.append(det)
                                            elif "egg" in lbl or "fruit" in lbl or "ball" in lbl:
                                                # 障礙物允許 NaN (只做佔用檢查)
                                                others.append(det)

                                        # 2. 空間鎖定 (Spatial Locking)
                                        locked_container = None
                                        min_dist = 0.10  # 10cm 鎖定閾值
                                        
                                        if hasattr(main, 'saved_container_pos') and main.saved_container_pos is not None:
                                            target_xy = main.saved_container_pos[:2]
                                            
                                            for c in containers:
                                                c_xy = np.array(c["position"][:2])
                                                dist = np.linalg.norm(c_xy - target_xy)
                                                
                                                if dist < min_dist:
                                                    min_dist = dist
                                                    locked_container = c
                                        
                                        if locked_container is None:
                                            # 如果找不到鎖定的容器，但只看到一個容器且距離不太遠，勉強接受 (防抖動)
                                            if len(containers) == 1:
                                                locked_container = containers[0]
                                                print(f"⚠️ [Phase 2] 未找到鎖定目標，但視野內只有一個容器，嘗試使用...")
                                            else:
                                                # 如果真的找不到，或者有多個但都太遠，就繼續等待
                                                pass

                                        # 3. 佔用檢查 (Occupancy Check)
                                        if locked_container is not None:
                                            is_occupied = False
                                            container_pos_2d = np.array(locked_container["position"][:2])
                                            container_z = locked_container["position"][2]
                                            
                                            for other in others:
                                                other_pos = np.array(other["position"][:2])
                                                other_z = other["position"][2]
                                                has_invalid_depth = np.isnan(other_z)
                                                
                                                # 方法 1: 3D 距離 (僅有效深度)
                                                if not has_invalid_depth:
                                                    dist_3d = np.linalg.norm(container_pos_2d - other_pos)
                                                    if dist_3d < settings["operation"]["container_overlap_threshold"]:
                                                        print(f"⚠️ [Phase 2] 容器佔用檢查失敗: 3D 距離 {dist_3d*1000:.0f}mm ({other['label']})")
                                                        is_occupied = True
                                                        break
                                                
                                                # 方法 2: 2D BBox 重疊 (嚴格)
                                                c_bbox = locked_container.get("bbox")
                                                o_bbox = other.get("bbox")
                                                
                                                if c_bbox and o_bbox:
                                                    cx1, cy1, cx2, cy2 = c_bbox
                                                    ox1, oy1, ox2, oy2 = o_bbox
                                                    other_center_x = (ox1 + ox2) / 2
                                                    other_center_y = (oy1 + oy2) / 2
                                                    
                                                    if cx1 <= other_center_x <= cx2 and cy1 <= other_center_y <= cy2:
                                                        if has_invalid_depth:
                                                            print(f"⚠️ [Phase 2] 容器佔用檢查失敗: 2D重疊+無效深度 ({other['label']})")
                                                            is_occupied = True
                                                            break
                                                        else:
                                                            z_diff = (other_z - container_z) * 1000
                                                            # 這裡不做高度過濾，除非非常確定 (e.g. < 5mm)
                                                            print(f"⚠️ [Phase 2] 容器佔用檢查失敗: 2D重疊+有效深度 ({other['label']} +{z_diff:.1f}mm)")
                                                            is_occupied = True
                                                            break
                                            
                                            if is_occupied:
                                                print(f"🛑 [Phase 2] 目標容器已被佔用！中止放置。")
                                                
                                                # 標記為已佔用
                                                main.occupied_containers.append(container_pos_2d)
                                                
                                                # 中止並返回掃描
                                                main.container_waiting_for_redetect = False
                                                detect_trigger.value = 0
                                                # 回到 SCANNING_CONTAINER 狀態
                                                current_state = State.SCANNING_CONTAINER
                                                cmd_plan = None
                                                past_target_pos = None
                                                continue  # 跳出，不執行下面的放置邏輯

                                            # ===== 通過檢查，執行放置 =====
                                            new_pos = np.array(locked_container["position"])
                                            
                                            print(f"")
                                            print(f"======== 容器精確偵測完成 (單幀) ========")
                                            print(f"✅ [鎖定成功] 距離 Phase 1 目標 {min_dist*1000:.1f}mm")
                                            print(f"📸 偵測座標: X={new_pos[0]*1000:.0f}mm Y={new_pos[1]*1000:.0f}mm Z={new_pos[2]*1000:.0f}mm")
                                            
                                            # 應用容器偏移量
                                            final_pos = new_pos.copy()
                                            # ========== 安全 Z 限制 (基於真實 Fanuc 座標) ==========
                                            # 1. 取得當前 Base Offset
                                            active_base_offset_z = settings["calibration"]["base_offset_z"]
                                            
                                            # 2. 計算目標在 Fanuc 座標系的高度
                                            fanuc_target_z_mm = (final_pos[2] * 1000) - (active_base_offset_z * 1000)
                                            
                                            # 3. 取得安全底限 (-190mm)
                                            desktop_limit_mm = settings["safety"]["desktop_height_limit"] * 1000
                                            
                                            if fanuc_target_z_mm < desktop_limit_mm:
                                                print(f"⚠️ [容器 Phase 2] Z 安全限制觸發 (Fanuc Frame): {fanuc_target_z_mm:.0f}mm < {desktop_limit_mm:.0f}mm")
                                                # 強制設為安全底限
                                                fanuc_target_z_mm = desktop_limit_mm
                                                # 轉回 MotionGen 座標
                                                final_pos[2] = (fanuc_target_z_mm + (active_base_offset_z * 1000)) / 1000.0
                                                print(f"   → 修正後 MotionGen Z={final_pos[2]*1000:.0f}mm (Fanuc {fanuc_target_z_mm:.0f}mm)")

                                            print(f"===========================================")
                                            print(f"")
                                            
                                            # 使用精確座標計算 Phase 2 目標
                                            approach_pos = final_pos.copy()
                                            approach_pos[2] += settings["operation"]["container_approach_height"]
                                            
                                            target_cube.set_world_pose(
                                                position=approach_pos,
                                                orientation=main.saved_container_orientation
                                            )
                                            
                                            print(f"============ 🧹 Phase 2 開始 ============")
                                            print(f"[Phase 2] 目標: X={approach_pos[0]*1000:.0f}mm Y={approach_pos[1]*1000:.0f}mm Z={approach_pos[2]*1000:.0f}mm")
                                            print(f"===========================================")
                                            
                                            past_target_pos = approach_pos
                                            
                                            # 🔑 立即記錄此容器為已佔用
                                            container_detection_pos = final_pos[:2].copy()
                                            main.occupied_containers.append(container_detection_pos)
                                            print(f"📌 [記憶] 已將容器 @ X={container_detection_pos[0]*1000:.0f}mm Y={container_detection_pos[1]*1000:.0f}mm 標記為佔用 (Total: {len(main.occupied_containers)})")
                                            
                                            main.container_approach_phase = 2
                                            main.container_waiting_for_redetect = False
                                            detect_trigger.value = 0
                                    except:
                                        pass
                                    
                                    # 超時處理 (60幀 ≈ 2秒)
                                    if main.container_redetect_timeout > 60:
                                        print(f"⚠️ [容器 Phase 1] 精確偵測超時！使用初次偵測結果...")
                                        detect_trigger.value = 0
                                        
                                        # 使用初次偵測結果
                                        approach_pos = main.saved_container_approach
                                        target_cube.set_world_pose(
                                            position=approach_pos,
                                            orientation=main.saved_container_orientation
                                        )
                                        
                                        past_target_pos = approach_pos
                                        main.container_approach_phase = 2
                                        main.container_waiting_for_redetect = False  # 清除等待標誌
                        except Exception as e:
                            print(f"⚠️ Phase 1 SQL error: {e}")

            elif current_state == State.PLACE_OBJECT:
                main.place_counter += 1
                
                # ===== 等待手臂穩定且到達目標後才釋放 =====
                if not main.place_arm_settled and sql_conn is not None:
                    try:
                        cursor = sql_conn.cursor()
                        cursor.execute("SELECT X, Y, Z FROM Coord_Status")
                        row = cursor.fetchone()
                        if row:
                            current_pos = np.array([float(x) for x in row])
                            
                            # 🔑 計算與目標的距離 (需要將 MotionGen 目標轉回 Fanuc Frame)
                            if past_target_pos is not None:
                                # 獲取當前有效的 base_offset
                                active_base_offset_z = settings["calibration"].get("base_offset_z", 0.0)
                                active_base_offset_x = settings["calibration"].get("base_offset_x", 0.0)
                                active_base_offset_y = settings["calibration"].get("base_offset_y", 0.0)
                                active_base_offset = np.array([active_base_offset_x, active_base_offset_y, active_base_offset_z]) * 1000
                                
                                # fanuc_target = motiongen_target (mm) - base_offset (mm)
                                fanuc_target_pos = (past_target_pos * 1000) - active_base_offset
                                
                                # 計算目前位置與目標的距離
                                dist_to_target = np.linalg.norm(current_pos[:3] - fanuc_target_pos[:3])
                                
                                # 顯示調試信息
                                if main.place_counter % 5 == 0:
                                    print(f"[放置距離檢查] 目標: {fanuc_target_pos[0]:.0f},{fanuc_target_pos[1]:.0f},{fanuc_target_pos[2]:.0f}")
                                    print(f"               距離: {dist_to_target:.1f}mm (閾值: 80mm)")
                            else:
                                dist_to_target = 0  # 沒有目標時跳過距離檢查
                            
                            if main.place_last_pos is not None:
                                pos_diff = np.linalg.norm(current_pos - main.place_last_pos)
                                
                                # 🔑 判定條件: 速度穩定 (<3mm) AND 距離夠近 (<80mm)
                                if pos_diff < 3 and dist_to_target < 80:
                                    main.place_stable_count += 1
                                    if main.place_stable_count >= 5:  # 連續 5 次穩定
                                        main.place_arm_settled = True
                                        print(f"✅ [放置] 手臂已穩定且到達目標 (距離={dist_to_target:.1f}mm) @ Z={current_pos[2]:.0f}mm，釋放夾爪...")
                                elif pos_diff < 3:
                                    # 穩定但未到達
                                    main.place_stable_count = 0
                                    if main.place_counter % 10 == 0:
                                        print(f"⏳ 手臂穩定但尚未到達放置目標 (距離={dist_to_target:.1f}mm > 80mm)...")
                                else:
                                    main.place_stable_count = 0
                                    if main.place_counter % 10 == 0:
                                        print(f"⏳ 等待手臂穩定... 位移={pos_diff:.1f}mm")
                            
                            main.place_last_pos = current_pos
                    except Exception as e:
                        print(f"❌ [放置] SQL查詢失敗: {e}")
                        main.place_arm_settled = True  # 出錯時直接繼續
                
                # 超時保護：最多等待 5 秒（約 150 幀）
                if main.place_counter > 150 and not main.place_arm_settled:
                    print("⚠️ 等待穩定超時，直接釋放")
                    main.place_arm_settled = True
                
                # 手臂穩定後才釋放夾爪
                if main.place_arm_settled:
                    print("🔓 Placing object (Opening Gripper)...")
                    if gripper:
                        gripper.release()
                    else:
                        print("🔓 (Simulated) Release...")
                    # 放置完成 (記錄已在 Phase 2 偵測時完成)
                    print(f"✅ 放置完成，當前已佔用容器數: {len(main.occupied_containers)}")
                    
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
                    
                    # ===== 回到待命點後等待 2 秒，讓相機穩定 =====
                    print("⏳ 等待 2 秒讓相機穩定...")
                    time.sleep(2.0)
                    print("✅ 相機穩定，開始掃描")
                    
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
