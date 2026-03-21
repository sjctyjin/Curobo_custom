#!/usr/bin/env python3
"""
================================================================================
Detection Demo with Robot Coordinate Transform
================================================================================

整合 Grounding DINO 偵測 + 手眼標定座標轉換

輸出:
- 相機座標 (Camera Frame): X_cam, Y_cam, Z_cam
- 機器人座標 (Base Frame): X_base, Y_base, Z_base

需要:
- RealSense D435i 相機
- 手眼標定參數 (config.py)
- 機器人當前位姿 (SQL 或手動輸入)
"""

import numpy as np
import cv2
import time
import argparse
from typing import Optional, Tuple

# Local modules
from grounding_dino_detector import GroundingDINODetector
from coordinate_transform import HandEyeTransform, MatrixHandEyeTransform
from config import HAND_EYE_CALIBRATION, CAMERA_CONFIG, DETECTION_CONFIG, CAMERA_TO_TCP_OFFSET, BASE_FRAME_OFFSET

# SQL Interface (optional)
try:
    import sys
    import os
    import json
    sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from teleop_collector import FanucSQLInterface
    HAS_SQL = True
except ImportError:
    HAS_SQL = False


def load_robot_settings():
    """Load robot settings from JSON file for dynamic offset configuration"""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    settings_file = os.path.join(script_dir, "robot_settings.json")
    
    if not os.path.exists(settings_file):
        return None
        
    try:
        with open(settings_file, "r") as f:
            return json.load(f)
    except Exception as e:
        print(f"⚠️ Failed to load robot_settings.json: {e}")
        return None


class DetectionWithTransform:
    """
    偵測器 + 座標轉換
    
    結合 Grounding DINO 和手眼標定，輸出機器人基座座標
    """
    
    def __init__(
        self,
        use_sql: bool = False,
        sql_server: str = "127.0.0.1",
        sql_database: str = "Fanuc"
    ):
        """
        初始化
        
        Args:
            use_sql: 是否從 SQL 讀取機器人位姿
            sql_server: SQL Server 位址
            sql_database: 資料庫名稱
        """
        # 手眼標定轉換器
        if HAND_EYE_CALIBRATION.get("use_matrix_mode", False):
            # 使用 ROS TF 矩陣模式
            self.transform = MatrixHandEyeTransform(
                camera_to_end_matrix=HAND_EYE_CALIBRATION["camera_to_end_matrix"],
                position_unit=HAND_EYE_CALIBRATION.get("matrix_position_unit", "m"),
                swap_camera_xy=HAND_EYE_CALIBRATION.get("swap_camera_xy", False),
                negate_camera_x=HAND_EYE_CALIBRATION.get("negate_camera_x", False),
                negate_camera_y=HAND_EYE_CALIBRATION.get("negate_camera_y", False),
                negate_result_z=HAND_EYE_CALIBRATION.get("negate_result_z", False),
                camera_tcp_offset_mm=HAND_EYE_CALIBRATION.get("camera_tcp_offset_mm", 0.0)
            )
            self.use_matrix_mode = True
        else:
            # 使用四元數模式
            self.transform = HandEyeTransform(
                position=HAND_EYE_CALIBRATION["position"],
                orientation=HAND_EYE_CALIBRATION["orientation"],
                orientation_format="xyzw",
                flip_camera_z=HAND_EYE_CALIBRATION.get("flip_camera_z", False),
                flip_camera_x=HAND_EYE_CALIBRATION.get("flip_camera_x", False),
                flip_camera_y=HAND_EYE_CALIBRATION.get("flip_camera_y", False),
                use_simple_axis_remap=HAND_EYE_CALIBRATION.get("use_simple_axis_remap", False),
                axis_remap=HAND_EYE_CALIBRATION.get("axis_remap", {})
            )
            self.use_matrix_mode = False
        
        # Grounding DINO 偵測器
        self.detector = GroundingDINODetector(
            use_realsense=True,
            width=CAMERA_CONFIG["width"],
            height=CAMERA_CONFIG["height"],
            min_depth=DETECTION_CONFIG["min_depth"],
            max_depth=DETECTION_CONFIG["max_depth"]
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
        
        # 手動設定的機器人位姿 (如果沒有 SQL)
        self.manual_ee_position = np.array([0.5, 0.0, 0.4])  # m
        self.manual_ee_orientation = np.array([0.0, 1.0, 0.0, 0.0])  # wxyz, pointing down
        self.manual_ee_wpr = (0.0, -90.0, 0.0)  # W, P, R in degrees
        
        print("✅ DetectionWithTransform initialized")
    
    def get_robot_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """
        取得機器人當前位姿
        
        Returns:
            (position [x,y,z] in m, orientation [w,x,y,z])
        """
        if self.sql_interface is not None:
            try:
                from scipy.spatial.transform import Rotation as R
                joints, pose, gripper, _ = self.sql_interface.read_robot_state()
                
                # pose: [X, Y, Z, W, P, R] (mm, degrees)
                position = np.array(pose[:3]) / 1000.0  # mm -> m
                
                # Fanuc WPR: W=Yaw(Z), P=Pitch(Y), R=Roll(X)
                rot = R.from_euler('ZYX', [pose[3], pose[4], pose[5]], degrees=True)
                quat_xyzw = rot.as_quat()  # [x, y, z, w]
                orientation_wxyz = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]])
                
                return position, orientation_wxyz
                
            except Exception as e:
                print(f"⚠️ Failed to read robot pose: {e}")
        
        # 返回手動設定的值
        return self.manual_ee_position.copy(), self.manual_ee_orientation.copy()
    
    def get_robot_pose_with_wpr(self) -> Tuple[np.ndarray, Tuple[float, float, float]]:
        """
        取得機器人當前位姿 (包含 WPR 角度)
        
        Returns:
            (position [x,y,z] in mm, (W, P, R) in degrees)
            注意: 位置單位是 mm，與之前的算法一致
        """
        if self.sql_interface is not None:
            try:
                joints, pose, gripper, _ = self.sql_interface.read_robot_state()
                
                # pose: [X, Y, Z, W, P, R] (mm, degrees)
                position = np.array(pose[:3])  # 保持 mm 單位
                wpr = (pose[3], pose[4], pose[5])  # W, P, R in degrees
                
                return position, wpr
                
            except Exception as e:
                print(f"⚠️ Failed to read robot pose: {e}")
        
        # 返回手動設定的值 (轉換成 mm)
        return self.manual_ee_position.copy() * 1000.0, self.manual_ee_wpr
    
    def set_manual_pose(self, x: float, y: float, z: float, w: float, p: float, r: float):
        """
        手動設定機器人位姿 (用於沒有 SQL 的情況)
        
        Args:
            x, y, z: 位置 (mm)
            w, p, r: 姿態 (degrees)
        """
        from scipy.spatial.transform import Rotation as R
        
        self.manual_ee_position = np.array([x, y, z]) / 1000.0  # mm -> m
        rot = R.from_euler('zyx', [r, p, w], degrees=True)
        quat_xyzw = rot.as_quat()
        self.manual_ee_orientation = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]])
        
        print(f"✅ Manual pose set: pos={self.manual_ee_position}, ori={self.manual_ee_orientation}")
    
    def detect_and_transform(
        self,
        query: str = "egg . paper cup .",
        visualize: bool = True
    ):
        """
        偵測物件並轉換到機器人座標
        
        Args:
            query: 偵測目標
            visualize: 是否顯示視覺化
            
        Returns:
            List of detections with both camera and base coordinates
        """
        # 偵測
        detections = self.detector.detect(query, visualize=False)
        
        # 取得畫面 (不論是否有偵測到都要顯示)
        color_image, depth_image = self.detector.get_frames()
        vis_image = color_image.copy() if (visualize and color_image is not None) else None
        
        # 取得機器人位姿 (根據模式選擇)
        if self.use_matrix_mode:
            ee_pos, ee_wpr = self.get_robot_pose_with_wpr()
        else:
            ee_pos, ee_ori = self.get_robot_pose()
        
        results = []
        
        if detections:
            for det in detections:
                result = det.copy()
                pos_cam = det["position_3d"]
                
                if pos_cam is not None:
                    # 轉換到基座座標系
                    point_camera = np.array(pos_cam)
                    
                    if self.use_matrix_mode:
                        # 矩陣模式: 使用 WPR 角度
                        point_base = self.transform.transform_point(
                            point_camera, ee_pos, ee_wpr
                        )
                    else:
                        # 四元數模式
                        point_base = self.transform.transform_point(
                            point_camera, ee_pos, ee_ori, "wxyz"
                        )
                    
                    # ===== 應用偏移補償 (優先使用 robot_settings.json) =====
                    settings = load_robot_settings()
                    
                    # Camera TCP Offset
                    if settings and settings.get("calibration", {}).get("camera_tcp_offset_enabled", False):
                        # 從 JSON 讀取 (單位: 米)
                        cam_offset = np.array([
                            settings["calibration"].get("camera_tcp_offset_x", 0.0),
                            settings["calibration"].get("camera_tcp_offset_y", 0.0),
                            settings["calibration"].get("camera_tcp_offset_z", 0.0)
                        ])
                        point_base = point_base + cam_offset
                    elif CAMERA_TO_TCP_OFFSET.get("enabled", False):
                        # 回落到 config.py
                        offset = np.array(CAMERA_TO_TCP_OFFSET.get("offset_m", [0, 0, 0]))
                        point_base = point_base + offset
                    
                    # Base Frame Offset
                    if settings and settings.get("calibration", {}).get("base_offset_z", 0) != 0:
                        # 從 JSON 讀取 (單位: 米)
                        base_offset = np.array([
                            settings["calibration"].get("base_offset_x", 0.0),
                            settings["calibration"].get("base_offset_y", 0.0),
                            settings["calibration"].get("base_offset_z", 0.0)
                        ])
                        point_base = point_base + base_offset
                    elif BASE_FRAME_OFFSET.get("enabled", False):
                        # 回落到 config.py
                        base_offset = np.array(BASE_FRAME_OFFSET.get("offset_m", [0, 0, 0]))
                        point_base = point_base + base_offset
                    
                    result["position_base"] = point_base.tolist()
                else:
                    result["position_base"] = None
                
                results.append(result)
                
                # 視覺化
                if vis_image is not None:
                    bbox = det["bbox"]
                    x1, y1, x2, y2 = bbox
                    cx, cy = det["position_2d"]
                    label = det["label"]
                    conf = det["confidence"]
                    
                    # 畫 bounding box 和中心點
                    cv2.rectangle(vis_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    cv2.circle(vis_image, (cx, cy), 5, (255, 0, 0), -1)
                    
                    if pos_cam is not None and result["position_base"] is not None:
                        X_cam, Y_cam, Z_cam = pos_cam
                        X_base, Y_base, Z_base = result["position_base"]
                        
                        # 顯示相機座標 (藍色)
                        text_cam = f"Cam: X{X_cam*1000:.0f} Y{Y_cam*1000:.0f} Z{Z_cam*1000:.0f}"
                        cv2.putText(vis_image, f"{label} {conf:.2f}", (x1, y1 - 45),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                        cv2.putText(vis_image, text_cam, (x1, y1 - 28),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 200, 0), 1)
                        
                        # 顯示機器人座標 (綠色)
                        text_base = f"Base: X{X_base*1000:.0f} Y{Y_base*1000:.0f} Z{Z_base*1000:.0f}"
                        cv2.putText(vis_image, text_base, (x1, y1 - 10),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 128), 1)
                    else:
                        cv2.putText(vis_image, f"{label} {conf:.2f}", (x1, y1 - 10),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                        cv2.putText(vis_image, "No depth", (x1, y2 + 15),
                                   cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        
        # 不論有沒有偵測到，都顯示視窗
        if vis_image is not None:
            # 十字線
            h, w = vis_image.shape[:2]
            cv2.line(vis_image, (w//2, 0), (w//2, h), (255, 255, 255), 1)
            cv2.line(vis_image, (0, h//2), (w, h//2), (255, 255, 255), 1)
            
            # 機器人位姿資訊
            pose_text = f"EE: X{ee_pos[0]*1000:.0f} Y{ee_pos[1]*1000:.0f} Z{ee_pos[2]*1000:.0f}"
            cv2.putText(vis_image, pose_text, (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
            
            # 顯示偵測數量
            det_count = len(results)
            status_text = f"Detections: {det_count}" if det_count > 0 else "No detections"
            cv2.putText(vis_image, status_text, (10, 55),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255) if det_count > 0 else (128, 128, 128), 1)
            
            cv2.imshow("Detection + Transform", vis_image)
        
        return results
    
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
    parser = argparse.ArgumentParser(description="Detection with Robot Coordinate Transform")
    parser.add_argument("--query", type=str, default="egg . paper cup . cup .",
                       help="偵測目標")
    parser.add_argument("--sql", action="store_true",
                       help="從 SQL 讀取機器人位姿")
    parser.add_argument("--pose", type=str, default=None,
                       help="手動設定位姿: X,Y,Z,W,P,R (mm, degrees)")
    args = parser.parse_args()
    
    print("=" * 60)
    print("Detection with Robot Coordinate Transform")
    print("=" * 60)
    print(f"Query: {args.query}")
    
    # 建立偵測器
    detector = DetectionWithTransform(use_sql=args.sql)
    
    # 手動設定位姿
    if args.pose:
        try:
            parts = [float(x) for x in args.pose.split(",")]
            if len(parts) == 6:
                detector.set_manual_pose(*parts)
        except:
            print("⚠️ Invalid pose format. Use: X,Y,Z,W,P,R")
    
    try:
        print("\nPress 'q' to quit...")
        print("Press 'p' to print current pose")
        
        while True:
            results = detector.detect_and_transform(args.query, visualize=True)
            
            if results:
                print(f"\n找到 {len(results)} 個物件:")
                for i, det in enumerate(results):
                    label = det["label"]
                    conf = det["confidence"]
                    pos_cam = det["position_3d"]
                    pos_base = det["position_base"]
                    
                    print(f"  [{i}] {label} ({conf:.2f})")
                    if pos_cam:
                        print(f"       相機座標: X={pos_cam[0]*1000:.1f}mm, Y={pos_cam[1]*1000:.1f}mm, Z={pos_cam[2]*1000:.1f}mm")
                    if pos_base:
                        print(f"       機器人座標: X={pos_base[0]*1000:.1f}mm, Y={pos_base[1]*1000:.1f}mm, Z={pos_base[2]*1000:.1f}mm")
            
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
            elif key == ord('p'):
                ee_pos, ee_ori = detector.get_robot_pose()
                print(f"\n當前機器人位姿:")
                print(f"  位置: {ee_pos * 1000} mm")
                print(f"  姿態 (wxyz): {ee_ori}")
                
    except KeyboardInterrupt:
        print("\n⚠️ Interrupted")
    finally:
        detector.close()
