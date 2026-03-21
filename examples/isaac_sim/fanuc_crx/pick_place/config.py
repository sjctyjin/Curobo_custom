#!/usr/bin/env python3
"""
================================================================================
Egg Pick and Place Demo - Configuration
================================================================================

包含所有可調整參數的配置檔案
"""

import numpy as np

# ============================================================================
# Hand-Eye Calibration (相機相對於末端執行器的位姿)
# ============================================================================
# 從 ROS TF 取得的精確變換矩陣 (link_6 -> d435_base_link)
# 🔑 Z 偏移: 正值讓手臂往上
# 修正: 設為 0.0，將控制權完全交給 robot_settings.json 的 camera_tcp_offset

# ================================================================================
# Hand-Eye Calibration Result (original from calibration)
# ================================================================================
# Quaternion (xyzw): [0.0056, -0.0034, 0.7109, 0.7032] → ~90° Z rotation
# Position (m): [0.1214, -0.0233, -0.1650]
# 
# Rotation matrix from quaternion:
#   R11 = -0.011,  R12 = -1.000,  R13 =  0.003
#   R21 =  1.000,  R22 = -0.011,  R23 = -0.013
#   R31 =  0.013,  R32 =  0.003,  R33 =  1.000

CAMERA_TO_END_MATRIX = [
    [ 0.011,  1.000, -0.003, -121.4],   # X: 121.4mm -> -121.4mm (Inverted row for correction)
    [ 1.000, -0.011, -0.013,  -23.3],   # Y: -23.3mm (from calibration)
    [ 0.013,  0.003,  1.000, 165.0],   # Z: -165.0mm (from calibration)
    [ 0.000,  0.000,  0.000,    1.0]
]

print(f"📐 Camera to End Matrix (from hand-eye calibration):")
for row in CAMERA_TO_END_MATRIX:
    print(f"   [{row[0]:8.4f} {row[1]:8.4f} {row[2]:8.4f} {row[3]:8.2f}]")

HAND_EYE_CALIBRATION = {
    # 使用調整後的矩陣模式
    "use_matrix_mode": True,
    "camera_to_end_matrix": CAMERA_TO_END_MATRIX,
    "matrix_position_unit": "mm",
    
    # 座標調整選項 (disabled - matrix handles axis transformation)
    "swap_camera_xy": False,
    "negate_camera_x": False,
    "negate_camera_y": False,
    "negate_result_z": False,
    "negate_camera_z": True,
    
    # 相機到 TCP 的偏移補償 (沿末端 X 方向, mm)
    # 🔑 設為 0: 偏移已包含在矩陣的 position 中
    "camera_tcp_offset_mm": 0.0,
    
    # 備用設定
    "use_simple_axis_remap": False,
}

# ============================================================================
# Camera to TCP Offset (相機到 TCP 的偏移)
# ============================================================================
# YOLO-World 路徑使用此偏移
# 測量: 手臂高了 59mm，所以 Z 要減少 0.059m

CAMERA_TO_TCP_OFFSET = {
    "enabled": True,
    # 偏移量 (米): [dx, dy, dz]
    "offset_m": [-0.04, 0.0, -0.029],  # Z: 0.030 - 0.059 = -0.029
}

# ============================================================================
# Base Frame Offset (基座座標系偏移)
# ============================================================================
# 用於修正 Fanuc World Frame 與 Isaac Sim World Frame 之間的差異
# 或修正桌面高度差異

BASE_FRAME_OFFSET = {
    "enabled": True,
    "offset_m": [0.0, 0.0, 0.245], # Isaac Sim Table Height
}

# ============================================================================
# RealSense Camera Settings
# ============================================================================
CAMERA_CONFIG = {
    "width": 640,
    "height": 480,
    "fps": 30,
    "depth_format": "z16",
    "color_format": "bgr8"
}

# ============================================================================
# Detection Models
# ============================================================================
# 偵測器選擇: "yolo_world" 或 "grounding_dino"
DETECTOR_CONFIG = {
    "backend": "yolo_world",  # 可選: "yolo_world", "grounding_dino"
    
    # 共用設定
    "confidence_threshold": 0.35,
    
    # YOLO-World 專用設定 (推薦用於堆疊物體偵測)
    "yolo_world": {
        "model_id": "yolov8x-worldv2",  # yolov8s/m/l/x-worldv2
        "use_stable_mode": True,  # 使用三幀平均穩定模式
        "height_tolerance_mm": 15.0,  # 高度相近判定閾值
        # 乒乓球/雞蛋場景
        "ball_queries": "orange ball . ping pong ball . table tennis ball .",
        "egg_queries": "egg . white egg . brown egg .",
        "cup_queries": "white cup . paper cup . cup .",
    },
    
    # Grounding DINO 設定 (通用場景)
    "grounding_dino": {
        "model_id": "IDEA-Research/grounding-dino-base",
        "box_threshold": 0.35,
        "text_threshold": 0.3,
    },
}

# Grounding DINO 設定 (保留向後相容)
GROUNDING_DINO_CONFIG = {
    "model_id": "IDEA-Research/grounding-dino-base",
    "box_threshold": 0.35,
    "text_threshold": 0.3,
    # 偵測查詢語句
    "egg_queries": "egg . white egg . brown egg .",
    "cup_queries": "paper cup . cup . disposable cup .",
    "combined_queries": "egg . white egg . paper cup . cup ."
}

# YOLOv8 模型路徑 (備選方案, 需要訓練)
EGG_MODEL_PATH = "path/to/egg_model.pt"  # TODO: 替換為實際 YOLOv8 權重路徑

# VLM 設定 (備選方案)
VLM_CONFIG = {
    "provider": "openai",  # "openai" or "local"
    "model": "gpt-4o",  # GPT-4V for OpenAI
    "api_key": None,  # 如果使用 OpenAI，請設定環境變數 OPENAI_API_KEY
    "local_endpoint": "http://localhost:11434/api/generate"  # 如果使用本地 Ollama
}

# ============================================================================
# Robot Configuration
# ============================================================================
def get_curobo_urdf_path(asset_rel_path="robot/crx_description/crx10ia_l.xx.urdf"):
    """
    動態尋找 CuRobo 安裝路徑下的 URDF
    """
    import os
    import curobo
    
    # 嘗試從 curobo 套件路徑尋找
    curobo_path = os.path.dirname(curobo.__file__)
    
    # 常見的安裝結構
    # 1. Source: src/curobo/content/assets/...
    # 2. Pip: site-packages/curobo/content/assets/...
    
    possible_paths = [
        os.path.join(curobo_path, "content", "assets", asset_rel_path),
        os.path.join(curobo_path, "..", "..", "content", "assets", asset_rel_path), # Try source root
    ]
    
    for path in possible_paths:
        if os.path.exists(path):
            return os.path.abspath(path)
            
    # Fallback: 使用相對路徑 (假設執行目錄在 examples/isaac_sim/pick_place)
    # 往上找 curobo root
    fallback = os.path.abspath(os.path.join(os.getcwd(), "../../../src/curobo/content/assets", asset_rel_path))
    return fallback

ROBOT_CONFIG = {
    "robot_yml": "cr10_ial.yml",  # CuRobo 機器人配置檔
    "urdf_path": get_curobo_urdf_path(),
    "base_link": "link_2",
    "ee_link": "link_6"
}

# SQL Server 設定
SQL_CONFIG = {
    "server": "127.0.0.1",
    "database": "Fanuc",
    "user": "sa",
    "password": "pass"
}

# Gripper 設定
GRIPPER_CONFIG = {
    "port": "COM5",
    "open_position": 100,  # mm
    "close_position": 0,   # mm
    "grasp_threshold": 10  # mm, 如果開闔度小於此值視為抓空
}

# ============================================================================
# Pick and Place Parameters
# ============================================================================
PICK_PLACE_CONFIG = {
    # 夾取高度偏移 (從雞蛋上方多高開始下降)
    "approach_height_offset": 0.05,  # 50mm
    
    # 放置高度偏移 (從紙杯上方多高放置)
    "place_height_offset": 0.08,  # 80mm
    
    # 抓取後抬升高度
    "lift_height": 0.10,  # 100mm
    
    # 下降速度係數 (越小越慢)
    "approach_speed_factor": 0.3,
    
    # 預設夾爪姿態 (從上往下抓取)
    "default_grasp_orientation": [0, 1, 0, 0],  # [w, x, y, z] 四元數, 指向下
    
    # 最大重試次數
    "max_grasp_retries": 3
}

# ============================================================================
# Detection Confidence Thresholds
# ============================================================================
DETECTION_CONFIG = {
    "egg_confidence_threshold": 0.5,
    "cup_confidence_threshold": 0.5,
    "min_depth": 0.1,  # 最小深度 (m)
    "max_depth": 5,  # 最大深度 (m)
    # Grounding DINO 閾值
    "grounding_dino_box_threshold": 0.35,
    "grounding_dino_text_threshold": 0.3
}

# ============================================================================
# Safety Limits (Restored)
# ============================================================================
SAFE_Z_LIMIT = -0.300

