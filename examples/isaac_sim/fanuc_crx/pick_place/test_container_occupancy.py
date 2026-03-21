
import cv2
import numpy as np
import time
import json
import os
import sys

# 添加當前目錄到 path 以便 import yolo_world_detector

try:
    from yolo_world_detector import YOLOWorldDetector
except ImportError:
    print("❌ 找不到 yolo_world_detector.py! 請確認檔案在同一目錄。")
    sys.exit(1)

# ===== 載入設定 =====
def load_settings():
    try:
        with open("examples/isaac_sim/pick_place/robot_settings.json", "r") as f:
            return json.load(f)
    except Exception as e:
        print(f"⚠️ 無法載入 robot_settings.json, 使用預設值: {e}")
        return {
            "safety": {"desktop_height_limit": -0.3},
            "calibration": {"base_offset_z": 0.245},
            "operation": {
                "container_overlap_threshold": 0.06,
                "detection_query": "egg . orange ball . cup ."
            }
        }

settings = load_settings()
# 註: 桌面絕對高度檢查需要 Robot Transform，這裡比較難模擬
# 但我們可以做相對高度檢查

# ===== 參數 =====
OCCUPANCY_HEIGHT_THRESHOLD = 0.03  # 相對高度門檻: 30mm
WIDTH, HEIGHT = 640, 480

def main():
    print("🚀 啟動容器佔用視覺化測試工具...")
    print("按 'q' 或 'ESC' 退出")
    
    # 初始化偵測器
    detector = YOLOWorldDetector(
        confidence_threshold=0.3
    )
    
    # 設定類別
    queries = settings["operation"]["detection_query"]
    detector.set_classes(queries)
    print(f"📋 偵測類別: {queries}")
    
    try:
        while True:
            # 1. 取得影像
            color_img, depth_img = detector.get_frames()
            if color_img is None:
                continue
                
            # 2. 執行偵測
            detections = detector.detect(image=color_img, depth_image=depth_img, visualize=False)
            
            # 3. 分類物體
            containers = []
            others = []
            
            for det in detections:
                label = det["label"].lower()
                pos = det["position_3d"]
                if pos is None: continue # 跳過無效深度
                
                # 在此腳本中，我們直接使用 Camera Z (深度)
                # 注意：Camera Z 越大代表離相機越遠 (越低)
                det["camera_z"] = pos[2] # 這是深度 (米)
                
                if "cup" in label or "black circle" in label:
                    containers.append(det)
                elif "egg" in label or "ball" in label:
                    others.append(det)

            # 4. 繪圖與邏輯判斷
            debug_img = color_img.copy()
            
            # --- 找出基準深度 (相機座標系: 深度最大 = 最低 = 空杯底) ---
            max_depth = 0.0
            if len(containers) > 0:
                max_depth = max(c["camera_z"] for c in containers)
            
            # --- 判斷每個容器 ---
            for container in containers:
                cx, cy = container["position_2d"]
                x1, y1, x2, y2 = container["bbox"]
                depth = container["camera_z"]
                
                is_occupied = False
                reason = ""
                
                # 檢查 1: YOLO 標籤重疊 (2D BBox)
                for other in others:
                    ox1, oy1, ox2, oy2 = other["bbox"]
                    ocx, ocy = other["position_2d"]
                    
                    if x1 <= ocx <= x2 and y1 <= ocy <= y2:
                        # [深度驗證] 檢查這是真的蛋還是杯底？
                        # 如果物體高度跟容器底部差不多 (高度差 < 30mm)，那可能是誤判 (杯底反光)
                        obj_z = other["camera_z"]
                        z_diff = (max(max_depth, container["camera_z"]) - obj_z) * 1000 # 注意: camera_z 越大 = 越深 = 越低
                        # 修正: 在 Camera Frame, Z 越大代表越遠(越低)。
                        # 杯底 Z (container["camera_z"]) 應該是最大的 Z 值之一。
                        # 物體 Z (obj_z) 如果在杯底上面，Z 會比較小。
                        # 所以高度差 = (杯底 Z - 物體 Z)
                        
                        z_diff = (container["camera_z"] - obj_z) * 1000

                        if z_diff < 30: # 30mm 容許誤差
                            print(f"   🛡️ [誤判過濾] 容器內偵測到 {other['label']} 但高度過低 (+{z_diff:.1f}mm)，視為空杯底")
                        else:
                            is_occupied = True
                            reason = f"Label: {other['label']} (+{z_diff:.0f}mm)"
                            break
                
                # 檢查 2: 相對高度 (深度)
                # 如果 Depth < Max Depth - 15mm (代表離相機近了 15mm)
                # 注意：這只有在多個杯子時有效
                if not is_occupied and len(containers) > 1:
                    if depth < max_depth - OCCUPANCY_HEIGHT_THRESHOLD:
                         diff = (max_depth - depth) * 1000
                         is_occupied = True
                         reason = f"Height(Rel): +{diff:.1f}mm"
                
                # 繪圖
                color = (0, 255, 0) # 綠色 (空)
                status_text = f"EMPTY Z={depth*1000:.0f}mm"
                
                if is_occupied:
                    color = (0, 0, 255) # 紅色 (滿)
                    status_text = f"OCCUPIED [{reason}]"
                
                cv2.rectangle(debug_img, (x1, y1), (x2, y2), color, 2)
                cv2.putText(debug_img, status_text, (x1, y1-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
                cv2.putText(debug_img, container["label"], (x1, y1-25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

            # 顯示其他物體
            for other in others:
                x1, y1, x2, y2 = other["bbox"]
                cv2.rectangle(debug_img, (x1, y1), (x2, y2), (255, 200, 0), 1) # 藍色

            # 顯示資訊
            cv2.putText(debug_img, f"Base Depth (Lowest): {max_depth*1000:.1f}mm", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(debug_img, f"Containers: {len(containers)}", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            
            cv2.imshow("Container Occupancy Visualizer", debug_img)
            
            key = cv2.waitKey(1)
            if key == 27 or key == ord('q'):
                break
                
    except KeyboardInterrupt:
        pass
    finally:
        if 'detector' in locals():
            detector.release()
        cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
