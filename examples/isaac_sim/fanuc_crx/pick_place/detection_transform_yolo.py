#!/usr/bin/env python3
"""
================================================================================
YOLO-World + Robot Coordinate Transform
================================================================================

整合 YOLO-World 偵測 + 手眼標定座標轉換
專為堆疊物體設計 (金字塔形狀的乒乓球等)

特點:
1. 使用 YOLO-World 偵測個別小球 (優於 Grounding DINO)
2. 深度圖交叉驗證，確保先抓最高點
3. 輸出機器人基座座標 (Base Frame)

使用方式:
    python detection_transform_yolo.py --sql --query "orange ball . ping pong ball ."
"""

import numpy as np
import cv2
import time
import argparse
import os
import sys

# 設定路徑
EGG_PICK_PLACE_DIR = os.path.dirname(os.path.abspath(__file__))
if EGG_PICK_PLACE_DIR not in sys.path:
    sys.path.insert(0, EGG_PICK_PLACE_DIR)

from yolo_world_detector import YOLOWorldDetector
from coordinate_transform import MatrixHandEyeTransform
from config import HAND_EYE_CALIBRATION, CAMERA_TO_TCP_OFFSET, BASE_FRAME_OFFSET

# SQL Interface (optional)
try:
    from teleop_collector import FanucSQLInterface
    HAS_SQL = True
except ImportError:
    HAS_SQL = False


def load_robot_settings():
    """Load robot settings from JSON file"""
    import json
    settings_file = os.path.join(EGG_PICK_PLACE_DIR, "robot_settings.json")
    
    if not os.path.exists(settings_file):
        return None
        
    try:
        with open(settings_file, "r") as f:
            return json.load(f)
    except:
        return None


class YOLOWorldWithTransform:
    """
    YOLO-World 偵測 + 座標轉換
    
    輸出:
    - 相機座標 (Camera Frame)
    - 機器人座標 (Base Frame)
    - 最高點優先 (適合金字塔堆疊)
    """
    
    def __init__(self, use_sql: bool = False, sql_server: str = "127.0.0.1"):
        """
        初始化
        
        Args:
            use_sql: 是否從 SQL 讀取機器人位姿
            sql_server: SQL Server 位址
        """
        # 手眼標定轉換器
        self.transform = MatrixHandEyeTransform(
            camera_to_end_matrix=HAND_EYE_CALIBRATION["camera_to_end_matrix"],
            position_unit=HAND_EYE_CALIBRATION.get("matrix_position_unit", "m"),
            swap_camera_xy=HAND_EYE_CALIBRATION.get("swap_camera_xy", False),
            negate_camera_x=HAND_EYE_CALIBRATION.get("negate_camera_x", False),
            negate_camera_y=HAND_EYE_CALIBRATION.get("negate_camera_y", False),
            negate_result_z=HAND_EYE_CALIBRATION.get("negate_result_z", False),
            camera_tcp_offset_mm=HAND_EYE_CALIBRATION.get("camera_tcp_offset_mm", 0.0)
        )
        
        # YOLO-World 偵測器
        self.detector = YOLOWorldDetector(
            model_id="yolov8x-worldv2",
            use_realsense=True
        )
        
        # SQL 介面
        self.sql_interface = None
        if use_sql and HAS_SQL:
            try:
                from config import SQL_CONFIG, GRIPPER_CONFIG
                self.sql_interface = FanucSQLInterface(
                    server=SQL_CONFIG["server"],
                    user=SQL_CONFIG["user"],
                    password=SQL_CONFIG["password"],
                    database=SQL_CONFIG["database"],
                    gripper_port=GRIPPER_CONFIG["port"]
                )
                print("✅ SQL interface connected")
            except Exception as e:
                print(f"⚠️ SQL connection failed: {e}")
        
        # 手動設定的機器人位姿
        self.manual_ee_position = np.array([500.0, 0.0, 400.0])  # mm
        self.manual_ee_wpr = (0.0, -90.0, 0.0)
        
        print("✅ YOLOWorldWithTransform initialized")
    
    def get_robot_pose_with_wpr(self):
        """取得機器人當前位姿 (mm, degrees)"""
        if self.sql_interface is not None:
            try:
                joints, pose, gripper, _ = self.sql_interface.read_robot_state()
                position = np.array(pose[:3])  # mm
                wpr = (pose[3], pose[4], pose[5])  # degrees
                return position, wpr
            except Exception as e:
                print(f"⚠️ Failed to read robot pose: {e}")
        
        return self.manual_ee_position.copy(), self.manual_ee_wpr
    
    def detect_and_transform(
        self,
        query: str = "orange ball . ping pong ball .",
        use_highest_point: bool = True,
        container_roi: tuple = None,
        visualize: bool = True
    ):
        """
        偵測並轉換到機器人座標
        
        Args:
            query: 偵測目標
            use_highest_point: 是否使用深度最高點交叉驗證
            container_roi: 容器區域 (x1, y1, x2, y2)
            visualize: 是否視覺化
            
        Returns:
            {
                "target": 最佳抓取目標 (含 position_base),
                "all_detections": 所有偵測結果,
                "source": "yolo" 或 "depth_fallback"
            }
        """
        # 取得機器人位姿
        ee_pos, ee_wpr = self.get_robot_pose_with_wpr()
        
        # 執行偵測
        if use_highest_point:
            result = self.detector.detect_with_highest_point(
                query, 
                container_roi=container_roi,
                visualize=visualize
            )
        else:
            detections = self.detector.detect(query, visualize=visualize)
            result = {
                "target": detections[0] if detections else None,
                "all_detections": detections,
                "source": "yolo"
            }
        
        # 轉換所有偵測結果到 Base Frame
        settings = load_robot_settings()
        
        for det in result.get("all_detections", []):
            if det.get("position_3d"):
                pos_cam = np.array(det["position_3d"])
                
                # 轉換到基座座標
                point_base = self.transform.transform_point(pos_cam, ee_pos, ee_wpr)
                
                # 應用偏移 (從 JSON 或 config.py)
                if settings and settings.get("calibration", {}).get("camera_tcp_offset_enabled", False):
                    cam_offset = np.array([
                        settings["calibration"].get("camera_tcp_offset_x", 0.0),
                        settings["calibration"].get("camera_tcp_offset_y", 0.0),
                        settings["calibration"].get("camera_tcp_offset_z", 0.0)
                    ])
                    point_base = point_base + cam_offset
                elif CAMERA_TO_TCP_OFFSET.get("enabled", False):
                    offset = np.array(CAMERA_TO_TCP_OFFSET.get("offset_m", [0, 0, 0]))
                    point_base = point_base + offset
                
                # Base Frame Offset
                if settings and settings.get("calibration", {}).get("base_offset_z", 0) != 0:
                    base_offset = np.array([
                        settings["calibration"].get("base_offset_x", 0.0),
                        settings["calibration"].get("base_offset_y", 0.0),
                        settings["calibration"].get("base_offset_z", 0.0)
                    ])
                    point_base = point_base + base_offset
                elif BASE_FRAME_OFFSET.get("enabled", False):
                    base_offset = np.array(BASE_FRAME_OFFSET.get("offset_m", [0, 0, 0]))
                    point_base = point_base + base_offset
                
                det["position_base"] = point_base.tolist()
            else:
                det["position_base"] = None
        
        # 更新 target 的 position_base
        if result.get("target") and result["target"].get("position_3d"):
            # 找到對應的偵測結果
            for det in result.get("all_detections", []):
                if det.get("bbox") == result["target"].get("bbox"):
                    result["target"]["position_base"] = det.get("position_base")
                    break
            
            # 如果是人工生成的 (depth fallback)
            if result["target"].get("is_artificial") and result["target"].get("position_3d"):
                pos_cam = np.array(result["target"]["position_3d"])
                point_base = self.transform.transform_point(pos_cam, ee_pos, ee_wpr)
                
                # 同樣應用偏移
                if settings and settings.get("calibration", {}).get("camera_tcp_offset_enabled", False):
                    cam_offset = np.array([
                        settings["calibration"].get("camera_tcp_offset_x", 0.0),
                        settings["calibration"].get("camera_tcp_offset_y", 0.0),
                        settings["calibration"].get("camera_tcp_offset_z", 0.0)
                    ])
                    point_base = point_base + cam_offset
                
                if settings and settings.get("calibration", {}).get("base_offset_z", 0) != 0:
                    base_offset = np.array([
                        settings["calibration"].get("base_offset_x", 0.0),
                        settings["calibration"].get("base_offset_y", 0.0),
                        settings["calibration"].get("base_offset_z", 0.0)
                    ])
                    point_base = point_base + base_offset
                
                result["target"]["position_base"] = point_base.tolist()
        
        return result
    
    def close(self):
        """釋放資源"""
        if self.detector:
            self.detector.close()
        if self.sql_interface:
            self.sql_interface.close()
        cv2.destroyAllWindows()


# ============================================================================
# 主程式
# ============================================================================
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="YOLO-World + Robot Coordinate Transform")
    parser.add_argument("--query", type=str, 
                       default="orange ball . ping pong ball . white cup .",
                       help="偵測目標")
    parser.add_argument("--sql", action="store_true",
                       help="從 SQL 讀取機器人位姿")
    parser.add_argument("--no-highest", action="store_true",
                       help="不使用深度最高點交叉驗證")
    args = parser.parse_args()
    
    print("=" * 60)
    print("YOLO-World + Robot Coordinate Transform")
    print("=" * 60)
    print(f"Query: {args.query}")
    print(f"SQL: {args.sql}")
    print(f"Use Highest Point: {not args.no_highest}")
    print()
    print("Press 'q' to quit")
    print("=" * 60)
    
    detector = YOLOWorldWithTransform(use_sql=args.sql)
    
    try:
        while True:
            result = detector.detect_and_transform(
                args.query,
                use_highest_point=not args.no_highest,
                visualize=True
            )
            
            if result.get("target"):
                t = result["target"]
                pos_base = t.get("position_base")
                if pos_base:
                    print(f"🎯 Target: {t['label']}")
                    print(f"   Camera: Z={t['position_3d'][2]*1000:.0f}mm")
                    print(f"   Base:   X={pos_base[0]*1000:.0f}mm Y={pos_base[1]*1000:.0f}mm Z={pos_base[2]*1000:.0f}mm")
                    print(f"   Source: {result['source']}")
                    if t.get("is_artificial"):
                        print(f"   ⚠️ AI 漏看，使用深度圖生成")
                    print()
            
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
                
    except KeyboardInterrupt:
        print("\n⚠️ Interrupted")
    finally:
        detector.close()
