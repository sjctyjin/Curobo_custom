#!/usr/bin/env python3
"""
================================================================================
YOLO-World Detector with Depth-Based Highest Point Detection
================================================================================

專為堆疊物體設計的偵測模組:
- 使用 YOLO-World 進行開放詞彙偵測 (比 Grounding DINO 更適合細分堆疊物體)
- 整合深度圖找最高點 (確保先抓最頂端的球)
- 交叉驗證：YOLO 偵測 + 深度最高點

使用方式:
    python yolo_world_detector.py --query "orange ball . ping pong ball ."
"""

import numpy as np
import cv2
import time
from typing import List, Dict, Optional, Tuple
import torch


class YOLOWorldDetector:
    """
    YOLO-World 開放詞彙偵測器
    
    特點:
    1. 比 Grounding DINO 更適合偵測堆疊的小物體
    2. 整合深度圖找最高點邏輯
    3. 支援 RealSense D435i 相機
    """
    
    def __init__(
        self,
        model_id: str = "yolov8x-worldv2",  # 可選: yolov8s-worldv2, yolov8m-worldv2, yolov8l-worldv2, yolov8x-worldv2
        use_realsense: bool = True,
        width: int = 640,
        height: int = 480,
        confidence_threshold: float = 0.3,
        device: str = None
    ):
        """
        初始化 YOLO-World 偵測器
        
        Args:
            model_id: YOLO-World 模型版本
            use_realsense: 是否使用 RealSense 相機
            width: 影像寬度
            height: 影像高度
            confidence_threshold: 信心閾值
            device: 運算裝置 (None = 自動選擇)
        """
        self.width = width
        self.height = height
        self.confidence_threshold = confidence_threshold
        
        # 設定裝置
        if device is None:
            self.device = "cuda" if torch.cuda.is_available() else "cpu"
        else:
            self.device = device
        print(f"🖥️ Using device: {self.device}")
        
        # 載入 YOLO-World 模型
        print(f"📦 Loading YOLO-World model: {model_id}...")
        try:
            from ultralytics import YOLO
            self.model = YOLO(f"{model_id}.pt")
            print(f"✅ YOLO-World model loaded successfully")
        except Exception as e:
            print(f"❌ Failed to load YOLO-World: {e}")
            print("   Please install: pip install ultralytics")
            raise
        
        # RealSense 相機
        self.pipeline = None
        self.align = None
        self.depth_scale = 1.0
        
        if use_realsense:
            self._init_realsense(width, height)
        
        # 當前偵測的類別列表
        self.current_classes = []
        
        # 三幀平均穩定化緩衝區
        self.sample_buffer = []
        self.max_samples = 3
        self.stability_threshold_mm = 30  # 位置穩定閾值 (mm)
        
        # 🔑 深度補正表 (根據像素位置補償誤差)
        # 格式: 畫面區域 -> 深度補正值 (米)
        # 負值 = 測量偏深 → 手臂會少下降 (避免撞桌)
        # 正值 = 測量偏淺 → 手臂會多下降
        self.depth_correction = {
            "top": -0.010,     # 畫面上方 (y < 0.33*height) 測量偏深, 補正 -20mm (減少下降)
            "bottom": 0.0,     # 畫面下方 (y > 0.67*height) 
            "center": 0.0,     # 畫面中央 無補正
        }
    
    def _init_realsense(self, width: int, height: int):
        """初始化 RealSense D435i 相機"""
        try:
            import pyrealsense2 as rs
            
            self.pipeline = rs.pipeline()
            config = rs.config()
            
            # 啟用 RGB 和 Depth 串流
            config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, 30)
            config.enable_stream(rs.stream.depth, width, height, rs.format.z16, 30)
            
            # 啟動相機
            profile = self.pipeline.start(config)
            
            # 取得深度比例
            depth_sensor = profile.get_device().first_depth_sensor()
            self.depth_scale = depth_sensor.get_depth_scale()
            
            # Store intrinsics
            color_stream = profile.get_stream(rs.stream.color)
            self.intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
            print(f"📐 Intrinsics: fx={self.intrinsics.fx:.1f}, fy={self.intrinsics.fy:.1f}, ppx={self.intrinsics.ppx:.1f}, ppy={self.intrinsics.ppy:.1f}")
            
            # 設定對齊
            self.align = rs.align(rs.stream.color)
            
            # 暖機
            for _ in range(30):
                self.pipeline.wait_for_frames()
            
            print(f"✅ RealSense D435i initialized (Depth scale: {self.depth_scale:.6f})")
            
        except Exception as e:
            print(f"⚠️ RealSense initialization failed: {e}")
            self.pipeline = None
    
    def set_classes(self, text_queries: str):
        """
        設定要偵測的類別
        
        Args:
            text_queries: 偵測目標，用 " . " 分隔，例如 "orange ball . ping pong ball . white cup ."
        """
        # 解析類別
        classes = [q.strip() for q in text_queries.split(".") if q.strip()]
        self.current_classes = classes
        
        # 設定 YOLO-World 的類別
        self.model.set_classes(classes)
        print(f"🎯 Detection classes set: {classes}")
    
    def get_frames(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """
        取得 RGB 和 Depth 影像
        
        Returns:
            (color_image, depth_image): BGR 彩色影像和深度影像 (米)
        """
        if self.pipeline is None:
            return None, None
        
        import pyrealsense2 as rs
        
        frames = self.pipeline.wait_for_frames()
        aligned_frames = self.align.process(frames)
        
        color_frame = aligned_frames.get_color_frame()
        depth_frame = aligned_frames.get_depth_frame()
        
        if not color_frame or not depth_frame:
            return None, None
        
        color_image = np.asanyarray(color_frame.get_data())
        depth_image = np.asanyarray(depth_frame.get_data()) * self.depth_scale  # 轉換為米
        
        return color_image, depth_image
    
    def detect(
        self,
        text_queries: str = None,
        image: np.ndarray = None,
        depth_image: np.ndarray = None,
        visualize: bool = True
    ) -> List[Dict]:
        """
        執行 YOLO-World 偵測
        
        Args:
            text_queries: 偵測目標 (如果與上次不同，會重新設定)
            image: BGR 彩色影像 (None = 從相機取得)
            depth_image: 深度影像 (None = 從相機取得)
            visualize: 是否顯示視覺化
            
        Returns:
            偵測結果列表: [{"label", "confidence", "bbox", "position_3d", "position_2d"}, ...]
        """
        # 設定類別 (如果需要)
        if text_queries and text_queries.strip():
            classes = [q.strip() for q in text_queries.split(".") if q.strip()]
            if classes != self.current_classes:
                self.set_classes(text_queries)
        
        # 取得影像
        if image is None:
            image, depth_image = self.get_frames()
            if image is None:
                return []
        
        # 執行偵測
        results = self.model.predict(image, conf=self.confidence_threshold, verbose=False)
        
        detections = []
        
        if len(results) > 0 and results[0].boxes is not None:
            boxes = results[0].boxes
            
            for i in range(len(boxes)):
                # 取得 bounding box
                x1, y1, x2, y2 = boxes.xyxy[i].cpu().numpy().astype(int)
                confidence = float(boxes.conf[i].cpu().numpy())
                class_id = int(boxes.cls[i].cpu().numpy())
                
                # 取得類別名稱
                if class_id < len(self.current_classes):
                    label = self.current_classes[class_id]
                else:
                    label = f"class_{class_id}"
                
                # 計算中心點
                cx = (x1 + x2) // 2
                cy = (y1 + y2) // 2
                
                # 取得 3D 位置 (使用 ROI 中位數深度 + 位置補正)
                position_3d = None
                if depth_image is not None:
                    # 🔑 ROI 中位數深度 (比單點更穩定)
                    roi_half = 8  # 取 16x16 區域的中位數
                    roi_y1 = max(0, cy - roi_half)
                    roi_y2 = min(depth_image.shape[0], cy + roi_half)
                    roi_x1 = max(0, cx - roi_half)
                    roi_x2 = min(depth_image.shape[1], cx + roi_half)
                    
                    roi_depth = depth_image[roi_y1:roi_y2, roi_x1:roi_x2]
                    valid_depths = roi_depth[(roi_depth > 0.1) & (roi_depth < 3.0)]
                    
                    if len(valid_depths) > 0:
                        depth = np.median(valid_depths)  # 使用中位數
                        
                        # 🔑 根據像素位置應用深度補正
                        if cy < self.height * 0.33:
                            depth_correction = self.depth_correction.get("top", 0)
                        elif cy > self.height * 0.67:
                            depth_correction = self.depth_correction.get("bottom", 0)
                        else:
                            depth_correction = self.depth_correction.get("center", 0)
                        
                        depth_corrected = depth - depth_correction  # 減去補正值 (正值表示測量偏深)
                        
                        # Retrieve intrinsics from API
                        fx, fy = 607.0, 607.0  # fallback
                        ppx, ppy = self.width / 2, self.height / 2
                        
                        if hasattr(self, 'intrinsics') and self.intrinsics:
                            fx, fy = self.intrinsics.fx, self.intrinsics.fy
                            ppx, ppy = self.intrinsics.ppx, self.intrinsics.ppy
                        
                        x_3d = (cx - ppx) * depth_corrected / fx
                        y_3d = (cy - ppy) * depth_corrected / fy
                        z_3d = depth_corrected
                        
                        position_3d = [x_3d, y_3d, z_3d]
                    else:
                        # 🔑 節流警告 (每個標籤每2秒最多顯示一次)
                        import time
                        if not hasattr(self, '_depth_warn_times'):
                            self._depth_warn_times = {}
                        now = time.time()
                        if label not in self._depth_warn_times or now - self._depth_warn_times[label] > 2.0:
                            print(f"⚠️ [YOLO-World] Object '{label}' has INVALID depth (all values outside 0.1-3.0m). ROI min/max: {roi_depth.min():.3f}/{roi_depth.max():.3f}")
                            self._depth_warn_times[label] = now
                        position_3d = None
                
                detections.append({
                    "label": label,
                    "confidence": confidence,
                    "bbox": [x1, y1, x2, y2],
                    "position_2d": [cx, cy],
                    "position_3d": position_3d
                })
        
        # 視覺化
        if visualize:
            vis_image = image.copy()
            for det in detections:
                x1, y1, x2, y2 = det["bbox"]
                label = det["label"]
                conf = det["confidence"]
                
                # 畫 bounding box
                cv2.rectangle(vis_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                
                # 標籤
                text = f"{label} {conf:.2f}"
                cv2.putText(vis_image, text, (x1, y1 - 10),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                
                # 3D 位置
                if det["position_3d"]:
                    z_mm = det["position_3d"][2] * 1000
                    cv2.putText(vis_image, f"Z={z_mm:.0f}mm", (x1, y2 + 15),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 200, 0), 1)
            
            cv2.imshow("YOLO-World Detection", vis_image)
        
        return detections
    
    def find_highest_point_in_roi(
        self,
        depth_image: np.ndarray,
        roi: Tuple[int, int, int, int] = None,
        min_depth: float = 0.1,
        max_depth: float = 1.0
    ) -> Optional[Tuple[int, int, float]]:
        """
        在深度圖中找最高點 (距離相機最近的點)
        
        Args:
            depth_image: 深度影像 (米)
            roi: 感興趣區域 (x1, y1, x2, y2)，None = 整張圖
            min_depth: 最小有效深度 (米)
            max_depth: 最大有效深度 (米)
            
        Returns:
            (x, y, depth): 最高點的座標和深度，或 None
        """
        if depth_image is None:
            return None
        
        # 提取 ROI
        if roi is not None:
            x1, y1, x2, y2 = roi
            depth_roi = depth_image[y1:y2, x1:x2].copy()
            offset_x, offset_y = x1, y1
        else:
            depth_roi = depth_image.copy()
            offset_x, offset_y = 0, 0
        
        # 過濾無效深度
        valid_mask = (depth_roi > min_depth) & (depth_roi < max_depth)
        
        if not np.any(valid_mask):
            return None
        
        # 將無效區域設為一個很大的值
        depth_filtered = np.where(valid_mask, depth_roi, np.inf)
        
        # 找最小深度的位置 (離相機最近 = 最高)
        min_idx = np.unravel_index(np.argmin(depth_filtered), depth_filtered.shape)
        min_depth_value = depth_filtered[min_idx]
        
        if min_depth_value == np.inf:
            return None
        
        # 轉換回原始影像座標
        y = min_idx[0] + offset_y
        x = min_idx[1] + offset_x
        
        return (x, y, min_depth_value)
    
    def detect_with_highest_point(
        self,
        text_queries: str,
        container_roi: Tuple[int, int, int, int] = None,
        ball_size_px: int = 40,
        visualize: bool = True
    ) -> Dict:
        """
        偵測 + 深度最高點交叉驗證
        
        策略:
        1. 執行 YOLO-World 偵測
        2. 在容器 ROI 內找深度最高點
        3. 交叉驗證:
           - 如果最高點在某個偵測框內 -> 使用該偵測
           - 如果最高點不在任何框內 -> 生成人工 bbox (AI 漏看了)
        
        Args:
            text_queries: 偵測目標
            container_roi: 容器區域 (x1, y1, x2, y2)，None = 自動偵測
            ball_size_px: 預估的球大小 (像素)
            visualize: 是否視覺化
            
        Returns:
            {
                "target": 最佳抓取目標,
                "all_detections": 所有偵測結果,
                "highest_point": 深度最高點,
                "source": "yolo" 或 "depth_fallback"
            }
        """
        # 取得影像
        color_image, depth_image = self.get_frames()
        if color_image is None:
            return {"target": None, "all_detections": [], "highest_point": None, "source": None}
        
        # 執行 YOLO 偵測
        detections = self.detect(text_queries, color_image, depth_image, visualize=False)
        
        # 在容器 ROI 內找最高點
        # 如果沒有指定 ROI，嘗試自動偵測容器
        if container_roi is None and detections:
            # 使用所有偵測框的聯集作為 ROI
            all_x1 = min(d["bbox"][0] for d in detections)
            all_y1 = min(d["bbox"][1] for d in detections)
            all_x2 = max(d["bbox"][2] for d in detections)
            all_y2 = max(d["bbox"][3] for d in detections)
            # 擴展一點
            container_roi = (
                max(0, all_x1 - 50),
                max(0, all_y1 - 50),
                min(self.width, all_x2 + 50),
                min(self.height, all_y2 + 50)
            )
        
        highest_point = self.find_highest_point_in_roi(depth_image, container_roi)
        
        # 交叉驗證
        target = None
        source = None
        
        if highest_point is not None:
            hx, hy, h_depth = highest_point
            
            # 檢查最高點是否落在某個偵測框內
            for det in detections:
                x1, y1, x2, y2 = det["bbox"]
                if x1 <= hx <= x2 and y1 <= hy <= y2:
                    # 情況 A: 最高點在 YOLO 偵測框內
                    target = det.copy()
                    target["is_highest"] = True
                    source = "yolo"
                    break
            
            if target is None and len(detections) > 0:
                # 情況 B: 最高點不在任何框內 (AI 漏看)
                # 生成人工 bbox
                half_size = ball_size_px // 2
                artificial_bbox = [
                    max(0, hx - half_size),
                    max(0, hy - half_size),
                    min(self.width, hx + half_size),
                    min(self.height, hy + half_size)
                ]
                
                # 計算 3D 位置 (使用相機內參)
                fx, fy = 615.0, 615.0  # fallback
                cx_cam, cy_cam = self.width / 2, self.height / 2
                
                if hasattr(self, 'intrinsics') and self.intrinsics:
                    fx, fy = self.intrinsics.fx, self.intrinsics.fy
                    cx_cam, cy_cam = self.intrinsics.ppx, self.intrinsics.ppy
                
                x_3d = (hx - cx_cam) * h_depth / fx
                y_3d = (hy - cy_cam) * h_depth / fy
                
                target = {
                    "label": "highest_point_object",
                    "confidence": 0.99,  # 深度圖很確定有東西
                    "bbox": artificial_bbox,
                    "position_2d": [hx, hy],
                    "position_3d": [x_3d, y_3d, h_depth],
                    "is_highest": True,
                    "is_artificial": True  # 標記為人工生成
                }
                source = "depth_fallback"
                print(f"⚠️ AI 漏看最高點！使用深度圖生成人工 bbox @ ({hx}, {hy}), Z={h_depth*1000:.0f}mm")
        
        # 如果還是沒有目標，選擇最淺 (最高) 的偵測
        if target is None and detections:
            valid_dets = [d for d in detections if d["position_3d"] is not None]
            if valid_dets:
                target = min(valid_dets, key=lambda d: d["position_3d"][2])
                target["is_highest"] = True
                source = "yolo"
        
        # 視覺化
        if visualize:
            vis_image = color_image.copy()
            
            # 畫所有偵測
            for det in detections:
                x1, y1, x2, y2 = det["bbox"]
                is_target = (target and det["bbox"] == target["bbox"])
                color = (0, 255, 0) if not is_target else (0, 255, 255)
                thickness = 2 if not is_target else 3
                
                cv2.rectangle(vis_image, (x1, y1), (x2, y2), color, thickness)
                cv2.putText(vis_image, f"{det['label']} {det['confidence']:.2f}",
                           (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
            
            # 畫最高點
            if highest_point:
                hx, hy, h_depth = highest_point
                cv2.circle(vis_image, (hx, hy), 8, (255, 0, 255), -1)
                cv2.putText(vis_image, f"HIGHEST Z={h_depth*1000:.0f}mm",
                           (hx + 10, hy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 2)
            
            # 畫人工生成的 bbox (如果有)
            if target and target.get("is_artificial"):
                x1, y1, x2, y2 = target["bbox"]
                cv2.rectangle(vis_image, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.putText(vis_image, "DEPTH FALLBACK", (x1, y1 - 10),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)
            
            # 畫容器 ROI
            if container_roi:
                cv2.rectangle(vis_image, 
                             (container_roi[0], container_roi[1]),
                             (container_roi[2], container_roi[3]),
                             (128, 128, 128), 1)
            
            # 狀態資訊
            status = f"Source: {source or 'None'} | Detections: {len(detections)}"
            cv2.putText(vis_image, status, (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
            
            # cv2.imshow("YOLO-World + Depth", vis_image) # 改由外部顯示
        
        return {
            "target": target,
            "all_detections": detections,
            "highest_point": highest_point,
            "source": source,
            "frame": vis_image if visualize else None  # 回傳畫面
        }
    
    def detect_stable(
        self,
        text_queries: str,
        container_roi: Tuple[int, int, int, int] = None,
        ball_size_px: int = 40,
        visualize: bool = True,
        height_tolerance_mm: float = 15.0
    ) -> Dict:
        """
        穩定偵測 - 三幀平均 + YOLO 優先
        
        策略:
        1. 收集 3 幀偵測結果
        2. 用 IQR 過濾離群值後取平均
        3. 當多顆球高度差不多時，優先選擇 YOLO 偵測到的球
        
        Args:
            text_queries: 偵測目標
            container_roi: 容器區域
            ball_size_px: 球大小 (像素)
            visualize: 是否視覺化
            height_tolerance_mm: 高度容差 (mm)，相同高度判定
            
        Returns:
            {
                "target": 穩定後的抓取目標,
                "all_detections": 所有偵測結果,
                "stable": True/False (是否已穩定),
                "samples_collected": 已收集的樣本數,
                "source": "yolo_priority" 或 "depth_fallback" 或 "yolo"
            }
        """
        # 執行單幀偵測
        result = self.detect_with_highest_point(
            text_queries, 
            container_roi, 
            ball_size_px, 
            visualize
        )
        
        # 如果沒有目標，清空緩衝區
        if result.get("target") is None or result["target"].get("position_3d") is None:
            return {
                "target": None,
                "all_detections": result.get("all_detections", []),
                "stable": False,
                "samples_collected": 0,
                "source": None
            }
        
        target = result["target"]
        detections = result.get("all_detections", [])
        
        # ===== 改進: 當有多顆球高度差不多時，優先選 YOLO 偵測的最高球 =====
        valid_yolo_dets = [d for d in detections if d.get("position_3d") is not None]
        
        if len(valid_yolo_dets) > 0:
            # 找出 YOLO 偵測中最高的球 (Z 最小)
            highest_yolo = min(valid_yolo_dets, key=lambda d: d["position_3d"][2])
            highest_yolo_z = highest_yolo["position_3d"][2] * 1000  # mm
            
            # 如果當前 target 是 depth_fallback，檢查是否有接近的 YOLO 偵測
            if target.get("is_artificial"):
                target_z = target["position_3d"][2] * 1000  # mm
                
                # 如果 YOLO 最高球和 depth 最高點高度差在容差內
                if abs(highest_yolo_z - target_z) < height_tolerance_mm:
                    # 優先使用 YOLO 偵測
                    target = highest_yolo.copy()
                    target["is_highest"] = True
                    result["source"] = "yolo_priority"
                    print(f"📍 高度相近，優先使用 YOLO 偵測: {highest_yolo['label']} Z={highest_yolo_z:.0f}mm")
            
            # 額外檢查：如果有多顆 YOLO 球高度相近，選最高的
            similar_height_balls = [
                d for d in valid_yolo_dets 
                if abs(d["position_3d"][2] * 1000 - highest_yolo_z) < height_tolerance_mm
            ]
            
            if len(similar_height_balls) > 1:
                # 選擇深度最小的 (最高的)
                target = min(similar_height_balls, key=lambda d: d["position_3d"][2])
                target["is_highest"] = True
                if not target.get("is_artificial"):
                    result["source"] = "yolo_priority"
        
        # ===== 收集樣本 =====
        sample = {
            "position": np.array(target["position_3d"]),
            "position_2d": target.get("position_2d", [0, 0]),
            "label": target.get("label", "unknown"),
            "source": result.get("source", "unknown")
        }
        self.sample_buffer.append(sample)
        
        # 檢查是否收集夠了
        if len(self.sample_buffer) < self.max_samples:
            print(f"📸 [穩定化 {len(self.sample_buffer)}/{self.max_samples}] Z={target['position_3d'][2]*1000:.0f}mm")
            return {
                "target": None,  # 尚未穩定，不返回目標
                "all_detections": detections,
                "stable": False,
                "samples_collected": len(self.sample_buffer),
                "source": result.get("source"),
                "frame": result.get("frame")  # 回傳畫面
            }
        
        # ===== 三幀取平均 (IQR 過濾) =====
        positions = np.array([s["position"] for s in self.sample_buffer])
        
        # Z 軸 IQR 過濾
        z_values = positions[:, 2]
        q1 = np.percentile(z_values, 25)
        q3 = np.percentile(z_values, 75)
        iqr = q3 - q1
        lower_bound = q1 - 1.5 * iqr if iqr > 0 else q1 - 0.01
        upper_bound = q3 + 1.5 * iqr if iqr > 0 else q3 + 0.01
        
        valid_mask = (z_values >= lower_bound) & (z_values <= upper_bound)
        valid_positions = positions[valid_mask]
        
        if len(valid_positions) < 2:
            # 有效樣本不足，使用全部
            valid_positions = positions
        
        # 計算平均位置
        avg_position = np.mean(valid_positions, axis=0)
        std_position = np.std(valid_positions, axis=0)
        
        # 檢查穩定性
        is_stable = std_position[2] * 1000 < self.stability_threshold_mm
        
        print(f"")
        print(f"======== 三幀平均穩定化 ========")
        print(f"總樣本: {len(positions)}, 有效: {len(valid_positions)}")
        print(f"平均: X={avg_position[0]*1000:.0f}mm Y={avg_position[1]*1000:.0f}mm Z={avg_position[2]*1000:.0f}mm")
        print(f"標準差: Z={std_position[2]*1000:.1f}mm (閾值: {self.stability_threshold_mm}mm)")
        print(f"穩定: {'✅' if is_stable else '❌'}")
        print(f"================================")
        print(f"")
        
        # 清空緩衝區
        self.sample_buffer = []
        
        # 建立穩定目標
        if is_stable:
            # 找最後一個最接近平均值的樣本的標籤
            last_label = self.sample_buffer[-1]["label"] if self.sample_buffer else target.get("label", "ball")
            
            stable_target = {
                "label": target.get("label", "ball"),
                "confidence": 0.95,
                "position_3d": avg_position.tolist(),
                "position_2d": target.get("position_2d"),
                "bbox": target.get("bbox"),
                "is_stable": True,
                "std_z_mm": std_position[2] * 1000
            }
            
            return {
                "target": stable_target,
                "all_detections": detections,
                "stable": True,
                "samples_collected": self.max_samples,
                "source": result.get("source"),
                "frame": result.get("frame")  # 回傳畫面
            }
        else:
            return {
                "target": None,
                "all_detections": detections,
                "stable": False,
                "samples_collected": 0,  # 重新開始
                "source": None,
                "frame": result.get("frame")  # 回傳畫面
            }
    
    def clear_sample_buffer(self):
        """清空樣本緩衝區"""
        self.sample_buffer = []
    
    def close(self):
        """釋放資源"""
        if self.pipeline:
            self.pipeline.stop()
        cv2.destroyAllWindows()


# ============================================================================
# 主程式 - 測試用
# ============================================================================
if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description="YOLO-World Detector with Depth-Based Highest Point")
    parser.add_argument("--query", type=str, 
                       default="orange ball . ping pong ball . white cup .",
                       help="偵測目標 (用 . 分隔)")
    parser.add_argument("--mode", type=str, choices=["simple", "highest", "stable"],
                       default="stable",
                       help="偵測模式: simple=純YOLO, highest=加深度最高點, stable=三幀平均穩定(推薦)")
    args = parser.parse_args()
    
    print("=" * 60)
    print("YOLO-World Detector with Depth-Based Highest Point")
    print("=" * 60)
    print(f"Query: {args.query}")
    print(f"Mode: {args.mode}")
    print()
    print("Press 'q' to quit")
    print("=" * 60)
    
    detector = YOLOWorldDetector(use_realsense=True)
    
    try:
        while True:
            if args.mode == "simple":
                detections = detector.detect(args.query, visualize=True)
                if detections:
                    print(f"Detected {len(detections)} objects")
            elif args.mode == "highest":
                result = detector.detect_with_highest_point(args.query, visualize=True)
                if result["target"]:
                    t = result["target"]
                    if t.get("position_3d"):
                        print(f"Target: {t['label']} @ Z={t['position_3d'][2]*1000:.0f}mm [Source: {result['source']}]")
            elif args.mode == "stable":
                # 使用三幀平均穩定模式
                result = detector.detect_stable(args.query, visualize=True)
                if result.get("stable") and result.get("target"):
                    t = result["target"]
                    print(f"")
                    print(f"🎯 穩定目標確認: {t['label']}")
                    print(f"   位置: X={t['position_3d'][0]*1000:.0f}mm Y={t['position_3d'][1]*1000:.0f}mm Z={t['position_3d'][2]*1000:.0f}mm")
                    print(f"   標準差 Z: {t.get('std_z_mm', 0):.1f}mm")
                    print(f"   來源: {result['source']}")
                    print(f"")
            
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q'):
                break
                
    except KeyboardInterrupt:
        print("\n⚠️ Interrupted")
    finally:
        detector.close()
