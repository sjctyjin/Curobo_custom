#!/usr/bin/env python3
"""
RealSense 3相機 測試與串流工具
===================================
功能：
1. 啟動高達 3 台相機 (Chest, Left Wrist, Right Wrist)
2. 在背景開啟 HTTP MJPEG 伺服器，可供 VR 或瀏覽器即時預覽
3. 用於測試 USB 頻寬是否足以同時撐起 3 台相機

Usage:
    python3 test_realsense.py --chest 339222070644 --right 218622270498 --left 218722270604
"""

import argparse
import time
import threading
import cv2
import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import pyrealsense2 as rs
except ImportError:
    print("❌ 請先安裝: pip install pyrealsense2")
    exit(1)

# --- 相機執行緒 ---
class RealSenseThread:
    def __init__(self, serial_no, name, width=640, height=480, fps=30):
        self.serial = serial_no
        self.name = name
        self.width = width
        self.height = height
        self.fps = fps
        self.running = False
        self.lock = threading.Lock()
        self.latest_frame = None
        self.thread = None
        self.available = False
        
    def start(self):
        if not self.serial:
            return
        try:
            self.pipeline = rs.pipeline()
            self.config = rs.config()
            self.config.enable_device(self.serial)
            self.config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
            
            self.pipeline.start(self.config)
            self.running = True
            self.available = True
            self.thread = threading.Thread(target=self._update, daemon=True)
            self.thread.start()
            print(f"✅ 📷 相機 [{self.name}] 啟動成功 (Serial: {self.serial})")
        except Exception as e:
            print(f"❌ 📷 相機 [{self.name}] 啟動失敗: {e}")
            self.available = False

    def _update(self):
        while self.running:
            try:
                frames = self.pipeline.wait_for_frames(timeout_ms=1000)
                color_frame = frames.get_color_frame()
                if not color_frame: continue
                
                img = np.asanyarray(color_frame.get_data())
                with self.lock:
                    self.latest_frame = img.copy()
            except Exception as e:
                pass
                
    def get_jpeg(self):
        with self.lock:
            if self.latest_frame is None:
                return None
            # 壓縮成 JPEG 以降低頻寬 (Quality 70)
            ret, jpeg = cv2.imencode('.jpg', self.latest_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            return jpeg.tobytes() if ret else None

    def stop(self):
        self.running = False
        if self.thread: self.thread.join(timeout=1.0)
        try:
            self.pipeline.stop()
        except: pass

# --- 全域相機實例 ---
cameras = {}

# --- HTTP 串流伺服器 ---
class MJPEGHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        cam_key = self.path.strip('/')
        
        if cam_key not in cameras or not cameras[cam_key].available:
            self.send_response(404)
            self.end_headers()
            self.wfile.write(b"Camera not found or not active")
            return
            
        self.send_response(200)
        self.send_header('Content-type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Access-Control-Allow-Origin', '*') # 重要：允許 VR 網頁跨網域存取
        self.end_headers()
        
        cam = cameras[cam_key]
        try:
            while True:
                jpeg = cam.get_jpeg()
                if jpeg:
                    self.wfile.write(b'--frame\r\n')
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', len(jpeg))
                    self.end_headers()
                    self.wfile.write(jpeg)
                    self.wfile.write(b'\r\n')
                time.sleep(0.033) # 約 30fps
        except Exception:
            pass # 客戶端斷開連線
            
    def log_message(self, format, *args):
        pass # 隱藏 HTTP 存取日誌以保持終端機乾淨

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--chest", type=str, default="", help="胸口相機 序列號 (D435i)")
    parser.add_argument("--right", type=str, default="", help="右手相機 序列號 (D405)")
    parser.add_argument("--left", type=str, default="", help="左手相機 序列號 (D405)")
    parser.add_argument("--port", type=int, default=8000, help="HTTP 串流 Port")
    args = parser.parse_args()

    global cameras
    cameras['chest'] = RealSenseThread(args.chest, "Chest")
    cameras['right_wrist'] = RealSenseThread(args.right, "Right Wrist")
    cameras['left_wrist'] = RealSenseThread(args.left, "Left Wrist")

    # 啟動所有指定的相機
    any_active = False
    for key, cam in cameras.items():
        if cam.serial:
            cam.start()
            if cam.available:
                any_active = True
                
    if not any_active:
        print("❌ 沒有啟動任何相機。請提供至少一個相機的序列號參數。")
        return

    # 啟動 HTTP 伺服器
    server = ThreadingHTTPServer(('0.0.0.0', args.port), MJPEGHandler)
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    
    print("\n" + "="*50)
    print("🚀 串流伺服器已啟動！")
    print(f"請在瀏覽器或 VR (同一區網內) 開啟以下網址觀看：")
    if cameras['chest'].available:
        print(f" ▶ 胸口: http://<Ubuntu_IP>:{args.port}/chest")
    if cameras['right_wrist'].available:
        print(f" ▶ 右手: http://<Ubuntu_IP>:{args.port}/right_wrist")
    if cameras['left_wrist'].available:
        print(f" ▶ 左手: http://<Ubuntu_IP>:{args.port}/left_wrist")
    print("="*50)
    print("按 Ctrl+C 結束測試")

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("\n🛑 關閉中...")
        server.shutdown()
        for cam in cameras.values():
            cam.stop()
        print("✅ 完成")

if __name__ == "__main__":
    main()
