#!/usr/bin/env python3
"""
================================================================================
Grounding DINO Object Detector
================================================================================

使用 Grounding DINO 進行開放詞彙物件偵測

支援偵測:
- 雞蛋 (egg)
- 紙杯 (paper cup, cup)
- 任何你指定的物件

特點:
- 不需要訓練模型
- 使用文字描述即可偵測物件
- 支援 GPU 加速
"""

import numpy as np
import time
from typing import List, Dict, Optional, Tuple

# PyTorch & Transformers
try:
    import torch
    from transformers import AutoProcessor, AutoModelForZeroShotObjectDetection
    HAS_GROUNDING_DINO = True
except ImportError:
    HAS_GROUNDING_DINO = False
    print("⚠️ transformers 未安裝: pip install transformers torch")

# OpenCV
try:
    import cv2
    HAS_OPENCV = True
except ImportError:
    HAS_OPENCV = False
    print("⚠️ opencv 未安裝: pip install opencv-python")

# RealSense
try:
    import pyrealsense2 as rs
    HAS_REALSENSE = True
except ImportError:
    HAS_REALSENSE = False
    print("⚠️ pyrealsense2 未安裝: pip install pyrealsense2")


class GroundingDINODetector:
    """
    Grounding DINO 開放詞彙物件偵測器
    
    可同時偵測雞蛋和紙杯，使用文字查詢
    """
    
    def __init__(
        self,
        model_id: str = "IDEA-Research/grounding-dino-base",
        device: Optional[str] = None,
        box_threshold: float = 0.35,
        text_threshold: float = 0.3,
        # RealSense 設定
        use_realsense: bool = True,
        width: int = 640,
        height: int = 480,
        fps: int = 30,
        min_depth: float = 0.1,
        max_depth: float = 5#1.5
    ):
        """
        初始化偵測器
        
        Args:
            model_id: Grounding DINO 模型 ID
            device: 運算設備 ("cuda" 或 "cpu")
            box_threshold: 邊界框信心閾值
            text_threshold: 文字匹配閾值
            use_realsense: 是否使用 RealSense 相機
            width: 影像寬度
            height: 影像高度
            fps: 幀率
            min_depth: 最小有效深度 (m)
            max_depth: 最大有效深度 (m)
        """
        # 設備設定
        if device is None:
            self.device = "cuda" if torch.cuda.is_available() else "cpu"
        else:
            self.device = device
        print(f"🖥️ Using device: {self.device}")
        
        self.box_threshold = box_threshold
        self.text_threshold = text_threshold
        self.width = width
        self.height = height
        self.fps = fps
        self.min_depth = min_depth
        self.max_depth = max_depth
        
        # 模型
        self.processor = None
        self.model = None
        
        # RealSense
        self.use_realsense = use_realsense
        self.pipeline = None
        self.align = None
        # 相機內參 (和 ROS camera_info 一樣的 K 矩陣)
        self.camera_intrinsics = None  # 3x3 K matrix
        self.fx = None
        self.fy = None
        self.ppx = None
        self.ppy = None
        
        # 初始化
        self._init_model(model_id)
        if use_realsense:
            self._init_realsense()
        
        print(f"✅ GroundingDINODetector initialized")
    
    def _init_model(self, model_id: str):
        """載入 Grounding DINO 模型"""
        if not HAS_GROUNDING_DINO:
            print("❌ Grounding DINO not available")
            return
        
        print(f"⏳ Loading Grounding DINO model: {model_id}")
        print("   (First run will download ~1GB weights)")
        
        try:
            self.processor = AutoProcessor.from_pretrained(model_id)
            self.model = AutoModelForZeroShotObjectDetection.from_pretrained(model_id).to(self.device)
            print("✅ Grounding DINO model loaded")
        except Exception as e:
            print(f"❌ Failed to load model: {e}")
    
    def _init_realsense(self):
        """
        初始化 RealSense 相機
        
        等同 ROS 的:
        - /camera/camera/color/image_rect_raw
        - /camera/camera/aligned_depth_to_color/image_raw
        - /camera/camera/color/camera_info (K matrix)
        """
        if not HAS_REALSENSE:
            print("⚠️ RealSense not available (pip install pyrealsense2)")
            return
        
        try:
            self.pipeline = rs.pipeline()
            config = rs.config()
            
            # 啟用彩色和深度串流
            config.enable_stream(
                rs.stream.color, self.width, self.height,
                rs.format.bgr8, self.fps
            )
            config.enable_stream(
                rs.stream.depth, self.width, self.height,
                rs.format.z16, self.fps
            )
            
            # 啟動 pipeline
            profile = self.pipeline.start(config)
            
            # ===== 取得相機內參 (等同 ROS camera_info_callback) =====
            color_stream = profile.get_stream(rs.stream.color)
            color_intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
            
            self.fx = color_intrinsics.fx
            self.fy = color_intrinsics.fy
            self.ppx = color_intrinsics.ppx
            self.ppy = color_intrinsics.ppy
            
            # 建立 K 矩陣 (和 ROS CameraInfo.K 一樣)
            self.camera_intrinsics = np.array([
                [self.fx, 0, self.ppx],
                [0, self.fy, self.ppy],
                [0, 0, 1]
            ])
            
            # 對齊深度到彩色 (等同 aligned_depth_to_color topic)
            self.align = rs.align(rs.stream.color)
            
            print(f"✅ RealSense D435i initialized")
            print(f"   Resolution: {self.width}x{self.height} @ {self.fps}fps")
            print(f"   fx: {self.fx:.2f}, fy: {self.fy:.2f}")
            print(f"   ppx: {self.ppx:.2f}, ppy: {self.ppy:.2f}")
            
        except Exception as e:
            print(f"❌ RealSense init failed: {e}")
            print("💡 請確認:")
            print("   1. D435i 已連接到 USB 3.0 埠")
            print("   2. 沒有其他程式佔用相機")
            print("   3. 已安裝 pyrealsense2")
            self.pipeline = None
    
    def get_frames(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """
        取得對齊的 RGB 和 Depth 影像
        
        等同 ROS 的:
        - image_callback (color_image)
        - depth_callback (depth_image, aligned)
        
        Returns:
            (color_image BGR, depth_image uint16 mm) or (None, None)
        """
        if self.pipeline is None:
            return None, None
        
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=1000)
            
            # 對齊深度到彩色 (等同 /camera/camera/aligned_depth_to_color/image_raw)
            aligned_frames = self.align.process(frames)
            
            color_frame = aligned_frames.get_color_frame()
            depth_frame = aligned_frames.get_depth_frame()
            
            if not color_frame or not depth_frame:
                return None, None
            
            # 轉換為 numpy 陣列 (等同 cv_bridge.imgmsg_to_cv2)
            color_image = np.asanyarray(color_frame.get_data())  # BGR
            depth_image = np.asanyarray(depth_frame.get_data())  # uint16, mm
            
            return color_image, depth_image
            
        except Exception as e:
            print(f"❌ Error getting frames: {e}")
            return None, None
    
    def get_depth_with_median_filter(
        self,
        cx: int,
        cy: int,
        box: List[int],
        depth_image: np.ndarray,
        num_samples: int = 24
    ) -> float:
        """
        使用中值濾波取得更穩定的深度值 (參考 main_debug.py)
        
        Args:
            cx: 中心點 x
            cy: 中心點 y
            box: [x1, y1, x2, y2] bounding box
            depth_image: 深度影像 (mm)
            num_samples: 取樣數量
            
        Returns:
            深度值 (mm)，若無效返回 0
        """
        import random
        
        x1, y1, x2, y2 = box
        min_val = min(abs(x2 - x1), abs(y2 - y1))
        
        distance_list = []
        for _ in range(num_samples):
            bias = random.randint(-min_val // 4, min_val // 4)
            sample_x = int(np.clip(cx + bias, 0, self.width - 1))
            sample_y = int(np.clip(cy + bias, 0, self.height - 1))
            dist = depth_image[sample_y, sample_x]
            if dist > 0:
                distance_list.append(dist)
        
        if len(distance_list) == 0:
            return 0
        
        # 中值濾波: 排序後取中間範圍的平均值
        distance_list = np.array(distance_list)
        distance_list = np.sort(distance_list)
        n = len(distance_list)
        start_idx = max(0, n // 2 - n // 4)
        end_idx = min(n, n // 2 + n // 4)
        
        return float(np.mean(distance_list[start_idx:end_idx]))
    
    def pixel_to_3d(
        self,
        x: int,
        y: int,
        depth_image: np.ndarray,
        box: Optional[List[int]] = None,
        use_median_filter: bool = True
    ) -> Optional[np.ndarray]:
        """
        將 2D 像素座標轉換為 3D 相機座標
        
        Args:
            x: 像素 x 座標 (中心點)
            y: 像素 y 座標 (中心點)
            depth_image: 深度影像 (單位: mm)
            box: [x1, y1, x2, y2] bounding box (用於中值濾波)
            use_median_filter: 是否使用中值濾波
            
        Returns:
            [x, y, z] 相機座標系下的 3D 點 (m) 或 None
        """
        x = int(np.clip(x, 0, self.width - 1))
        y = int(np.clip(y, 0, self.height - 1))
        
        # 取得深度值 (使用中值濾波或單點)
        if use_median_filter and box is not None:
            depth_mm = self.get_depth_with_median_filter(x, y, box, depth_image)
        else:
            depth_mm = depth_image[y, x]
        
        depth = depth_mm / 1000.0  # mm -> m
        
        if depth < self.min_depth or depth > self.max_depth:
            return None
        
        # 計算 3D 座標 (等同 ROS 的 xyz_camera = depth * inv(K) @ uv)
        if self.camera_intrinsics is not None:
            # 方法 1: 矩陣運算 (和 ROS 一樣)
            # uv = np.array([x, y, 1.0])
            # xyz_camera = depth * np.linalg.inv(self.camera_intrinsics).dot(uv)
            
            # 方法 2: 直接計算 (等效但更快)
            X = (x - self.ppx) * depth / self.fx 
            Y = (y - self.ppy) * depth / self.fy
        # else:
        #     # 使用預設內參 (D435i 640x480 近似值)
        #     ppx, ppy = 322, 237
        #     fx = fy = 383
        #     X = (x - ppx) * depth / fx
        #     Y = (y - ppy) * depth / fy
        
        Z = depth
        
        return np.array([X, Y, Z])
    
    def detect(
        self,
        text_queries: str,
        image: Optional[np.ndarray] = None,
        depth_image: Optional[np.ndarray] = None,
        visualize: bool = False
    ) -> List[Dict]:
        """
        使用 Grounding DINO 偵測物件
        
        Args:
            text_queries: 以 " . " 分隔的物件描述，例如 "egg . paper cup . cup ."
            image: RGB 影像 (BGR 格式)，若為 None 從相機取得
            depth_image: 深度影像
            visualize: 是否顯示視覺化
            
        Returns:
            List of dicts: [
                {
                    "label": "egg",
                    "confidence": 0.85,
                    "bbox": [x1, y1, x2, y2],
                    "position_2d": [cx, cy],
                    "position_3d": [x, y, z] or None
                },
                ...
            ]
        """
        # 取得影像
        if image is None:
            image, depth_image = self.get_frames()
            if image is None:
                return self._mock_detection(text_queries)
        
        if self.model is None or self.processor is None:
            print("⚠️ Model not loaded, using mock detection")
            return self._mock_detection(text_queries)
        
        # Grounding DINO 推論
        start_time = time.time()
        
        inputs = self.processor(
            images=image, text=text_queries, return_tensors="pt"
        ).to(self.device)
        
        with torch.no_grad():
            outputs = self.model(**inputs)
        
        # 後處理
        target_sizes = torch.tensor([image.shape[:2]])
        results = self.processor.post_process_grounded_object_detection(
            outputs,
            target_sizes=target_sizes,
            threshold=self.box_threshold,
            text_threshold=self.text_threshold
        )
        
        inference_time = time.time() - start_time
        
        # 解析結果
        detections = []
        result = results[0]
        vis_image = image.copy() if visualize else None
        
        for box, score, label in zip(result["boxes"], result["scores"], result["labels"]):
            bbox = box.cpu().int().numpy().tolist()
            x1, y1, x2, y2 = bbox
            
            # 計算中心點
            cx = (x1 + x2) // 2
            cy = (y1 + y2) // 2
            
            # 計算 3D 座標 (使用中值濾波)
            position_3d = None
            if depth_image is not None:
                position_3d = self.pixel_to_3d(cx, cy, depth_image, box=bbox, use_median_filter=True)
            
            detection = {
                "label": label,
                "confidence": float(score),
                "bbox": bbox,
                "position_2d": [cx, cy],
                "position_3d": position_3d.tolist() if position_3d is not None else None
            }
            detections.append(detection)
            
            # 視覺化 (和 ROS 版本一樣的顯示方式)
            if visualize and HAS_OPENCV:
                # 畫 bounding box
                cv2.rectangle(vis_image, (x1, y1), (x2, y2), (0, 255, 0), 2)
                # 畫中心點
                cv2.circle(vis_image, (cx, cy), 5, (255, 0, 0), -1)
                
                if position_3d is not None:
                    X, Y, Z = position_3d
                    # 顯示 3D 座標 (mm)
                    text1 = f"{label} {score:.2f}"
                    text2 = f"X:{X*1000:.1f}mm Y:{Y*1000:.1f}mm"
                    text3 = f"Z:{Z*1000:.1f}mm"
                    cv2.putText(vis_image, text1, (x1, y1 - 35),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                    cv2.putText(vis_image, text2, (x1, y1 - 20),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
                    cv2.putText(vis_image, text3, (x1, y1 - 5),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
                else:
                    # 沒有深度時顯示
                    cv2.putText(vis_image, f"{label} {score:.2f}", (x1, y1 - 10),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                    cv2.putText(vis_image, "No depth", (x1, y1 + y2 - y1 + 15),
                               cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
        
        if visualize and vis_image is not None:
            # 畫中心十字 (和 ROS 版本一樣)
            h, w = vis_image.shape[:2]
            cv2.line(vis_image, (w//2, 0), (w//2, h), (255, 255, 255), 1)
            cv2.line(vis_image, (0, h//2), (w, h//2), (255, 255, 255), 1)
            
            # 顯示 FPS
            fps = 1.0 / inference_time if inference_time > 0 else 0
            cv2.putText(vis_image, f"FPS: {fps:.1f}", (10, 30),
                       cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.imshow("Grounding DINO Detection", vis_image)
            cv2.waitKey(1)
        
        return detections
    
    def detect_eggs(
        self,
        image: Optional[np.ndarray] = None,
        depth_image: Optional[np.ndarray] = None,
        visualize: bool = False
    ) -> List[Dict]:
        """
        偵測雞蛋
        
        Args:
            image: RGB 影像
            depth_image: 深度影像
            visualize: 是否顯示視覺化
            
        Returns:
            偵測結果列表
        """
        text_queries = "egg . white egg . brown egg ."
        return self.detect(text_queries, image, depth_image, visualize)
    
    def detect_cups(
        self,
        image: Optional[np.ndarray] = None,
        depth_image: Optional[np.ndarray] = None,
        visualize: bool = False
    ) -> List[Dict]:
        """
        偵測紙杯
        
        Args:
            image: RGB 影像
            depth_image: 深度影像
            visualize: 是否顯示視覺化
            
        Returns:
            偵測結果列表
        """
        text_queries = "paper cup . cup . disposable cup ."
        return self.detect(text_queries, image, depth_image, visualize)
    
    def detect_eggs_and_cups(
        self,
        image: Optional[np.ndarray] = None,
        depth_image: Optional[np.ndarray] = None,
        visualize: bool = False
    ) -> Tuple[List[Dict], List[Dict]]:
        """
        同時偵測雞蛋和紙杯
        
        Returns:
            (eggs, cups) 兩個偵測結果列表
        """
        text_queries = "egg . white egg . paper cup . cup ."
        all_detections = self.detect(text_queries, image, depth_image, visualize)
        
        eggs = []
        cups = []
        
        for det in all_detections:
            label = det["label"].lower()
            if "egg" in label:
                eggs.append(det)
            elif "cup" in label:
                cups.append(det)
        
        return eggs, cups
    
    def _mock_detection(self, text_queries: str) -> List[Dict]:
        """Mock 偵測結果"""
        if "egg" in text_queries.lower():
            return [{
                "label": "egg",
                "confidence": 0.85,
                "bbox": [280, 200, 360, 280],
                "position_2d": [320, 240],
                "position_3d": [0.0, 0.0, 0.25]
            }]
        elif "cup" in text_queries.lower():
            return [{
                "label": "paper cup",
                "confidence": 0.80,
                "bbox": [400, 250, 480, 350],
                "position_2d": [440, 300],
                "position_3d": [0.1, 0.05, 0.35]
            }]
        return []
    
    def close(self):
        """釋放資源"""
        if self.pipeline is not None:
            self.pipeline.stop()
            print("✅ RealSense stopped")
        
        # 清理 GPU 記憶體
        if self.model is not None:
            del self.model
            del self.processor
            if torch.cuda.is_available():
                torch.cuda.empty_cache()
            print("✅ Model unloaded")


def create_detector_from_config():
    """從 config.py 建立偵測器"""
    from config import CAMERA_CONFIG, DETECTION_CONFIG
    
    return GroundingDINODetector(
        width=CAMERA_CONFIG["width"],
        height=CAMERA_CONFIG["height"],
        fps=CAMERA_CONFIG["fps"],
        box_threshold=DETECTION_CONFIG.get("grounding_dino_box_threshold", 0.35),
        text_threshold=DETECTION_CONFIG.get("grounding_dino_text_threshold", 0.3),
        min_depth=DETECTION_CONFIG["min_depth"],
        max_depth=DETECTION_CONFIG["max_depth"]
    )


# ============================================================================
# 測試程式
# ============================================================================
if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--query", type=str, 
                       default="egg . paper cup . cup .",
                       help="偵測目標 (用 . 分隔)")
    parser.add_argument("--webcam", action="store_true",
                       help="使用 webcam 而非 RealSense")
    parser.add_argument("--camera", type=int, default=0,
                       help="Webcam index (預設: 0)")
    parser.add_argument("--visualize", action="store_true",
                       help="顯示視覺化")
    args = parser.parse_args()
    
    print("=" * 60)
    print("Grounding DINO Object Detection Test")
    print("=" * 60)
    print(f"Query: {args.query}")
    
    # 建立偵測器
    detector = GroundingDINODetector(use_realsense=not args.webcam)
    
    # Webcam 模式
    cap = None
    if args.webcam:
        print(f"📷 Opening webcam {args.camera}...")
        cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW)  # 使用 DirectShow (Windows)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        
        if not cap.isOpened():
            print(f"❌ Cannot open webcam {args.camera}")
            print("💡 嘗試以下方法:")
            print("   1. 關閉其他使用攝影機的程式")
            print("   2. 嘗試不同的 camera index: --camera 1")
            print("   3. 檢查攝影機是否正確連接")
            detector.close()
            exit(1)
        print(f"✅ Webcam {args.camera} opened")
    
    try:
        print("\nPress 'q' to quit...")
        while True:
            if args.webcam:
                ret, frame = cap.read()
                if not ret:
                    print("❌ Failed to grab frame")
                    time.sleep(0.1)
                    continue
                detections = detector.detect(
                    args.query, image=frame, visualize=args.visualize
                )
            else:
                detections = detector.detect(
                    args.query, visualize=args.visualize
                )
            
            if detections:
                print(f"\n找到 {len(detections)} 個物件:")
                for i, det in enumerate(detections):
                    label = det['label']
                    conf = det['confidence']
                    pos_2d = det['position_2d']
                    pos_3d = det['position_3d']
                    
                    if pos_3d is not None:
                        # 有 3D 座標 (單位: 公尺)
                        X, Y, Z = pos_3d
                        print(f"  [{i}] {label} ({conf:.2f}) @ 2D:({pos_2d[0]}, {pos_2d[1]})")
                        print(f"       -> 3D座標: X={X*1000:.1f}mm, Y={Y*1000:.1f}mm, Z={Z*1000:.1f}mm")
                    else:
                        print(f"  [{i}] {label} ({conf:.2f}) @ 2D:({pos_2d[0]}, {pos_2d[1]}) - 深度無效")
            
            if HAS_OPENCV:
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    break
                    
    except KeyboardInterrupt:
        print("\n⚠️ Interrupted")
    finally:
        detector.close()
        if cap is not None:
            cap.release()
        if HAS_OPENCV:
            cv2.destroyAllWindows()
