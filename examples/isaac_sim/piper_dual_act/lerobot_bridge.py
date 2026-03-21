#!/usr/bin/env python3
"""
LeRobot Bridge for Ubuntu (ZMQ Subscriber -> Piper Real Robot)
==============================================================
Running on: Ubuntu Robot PC
Connected to: Windows VR PC (ZMQ Publisher)

Function:
1. Subscribes to ZMQ stream from Windows (default port 5555).
2. Receives 14-DOF joint targets + 'real_active' flag + 'record' flag.
3. Drives dual Piper arms via native Linux CAN (can0, can1).
4. Records dataset in LeRobot format using RealSense cameras.

Usage:
    python lerobot_bridge.py --host <WINDOWS_IP>
"""

import zmq
import argparse
import time
import sys
import threading
import queue
import numpy as np
import cv2
import subprocess
from pathlib import Path
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# --- Dependencies Check ---
try:
    import pyrealsense2 as rs
except ImportError:
    print("❌ pyrealsense2 not found. Install: pip install pyrealsense2")
    # We might continue without cameras if user wants just robot control, but recording will fail.

try:
    from piper_sdk import *
    from piper_sdk import C_PiperInterface
except ImportError:
    print("❌ piper_sdk not found. Please install: pip install piper_sdk")
    sys.exit(1)

# --- Configuration ---
PIPER_DEG = 180.0 / np.pi * 1000
DATA_DIR = Path("./recorded_data")
DATA_DIR.mkdir(exist_ok=True)
RECORD_FPS = 30

# --- Camera Handling ---
class RealSenseThread:
    def __init__(self, serial_no, name, width=640, height=480, fps=30):
        self.serial = serial_no
        self.name = name
        self.width = width
        self.height = height
        self.fps = fps
        self.running = False
        self.available = False
        self.pipeline = None
        self.thread = None
        self.lock = threading.Lock()
        self.latest_frame = None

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
            print(f"📷 Camera [{self.name}] Started (Serial: {self.serial}).")
        except Exception as e:
            print(f"⚠️ Camera [{self.name}] Failed: {e}")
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
            except Exception:
                pass

    def get_frame(self):
        with self.lock:
            return self.latest_frame.copy() if self.latest_frame is not None else None
            
    def get_jpeg(self):
        with self.lock:
            if self.latest_frame is None: return None
            # Compress to JPEG for HTTP streaming (Quality 70)
            ret, jpeg = cv2.imencode('.jpg', self.latest_frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
            return jpeg.tobytes() if ret else None

    def stop(self):
        self.running = False
        if self.thread: self.thread.join(timeout=1.0)
        try:
            if self.pipeline: self.pipeline.stop()
        except Exception: pass


# --- Global Cameras Dictionary for HTTP Server ---
global_cameras = {}

class MJPEGHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        cam_key = self.path.strip('/')
        
        if cam_key not in global_cameras or not global_cameras[cam_key].available:
            self.send_response(404)
            self.end_headers()
            self.wfile.write(b"Camera not found or not active")
            return
            
        self.send_response(200)
        self.send_header('Content-type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Access-Control-Allow-Origin', '*') # Allow cross-origin requests from VR client
        self.end_headers()
        
        cam = global_cameras[cam_key]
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
                time.sleep(0.033) # Match 30 FPS stream
        except Exception:
            pass # Client disconnected
            
    def log_message(self, format, *args):
        pass # Suppress logging to keep console clean

# --- Helper Class: Data Recorder (Numpy + MP4, 不需要 LeRobot) ---
class DataRecorder:
    """
    錄製格式:
      recorded_data/
        episode_001/
          actions.npy          # (N, 14) VR 指令
          states.npy           # (N, 14) 真實關節角度
          timestamps.npy       # (N,) 時間戳
          cam_chest.mp4        # 胸口相機影片
          cam_wrist.mp4        # 手腕相機影片
          metadata.json        # fps, 長度, 起始時間等
    """
    def __init__(self, base_dir):
        self.base_dir = Path(base_dir)
        self.base_dir.mkdir(parents=True, exist_ok=True)
        self.is_recording = False
        self.episode_idx = self._find_next_episode_idx()
        
        # Buffers
        self.actions = []
        self.states = []
        self.timestamps = []
        self.video_writers = {}
        self.episode_dir = None
        self.start_time = None
        self.frame_count = 0
    
    def _find_next_episode_idx(self):
        """自動找到下一個 episode 編號"""
        existing = list(self.base_dir.glob("episode_*"))
        if not existing:
            return 1
        nums = []
        for p in existing:
            try:
                nums.append(int(p.name.split("_")[1]))
            except:
                pass
        return max(nums) + 1 if nums else 1
    
    def start_episode(self, cam_chest=None, cam_left_wrist=None, cam_right_wrist=None):
        ep_name = f"episode_{self.episode_idx:04d}"
        self.episode_dir = self.base_dir / ep_name
        self.episode_dir.mkdir(parents=True, exist_ok=True)
        
        # Clear buffers
        self.actions = []
        self.states = []
        self.timestamps = []
        self.frame_count = 0
        self.start_time = time.time()
        
        # Setup Video Writers
        self.video_writers = {}
        fourcc = cv2.VideoWriter_fourcc(*'mp4v')
        
        if cam_chest and cam_chest.available:
            path = str(self.episode_dir / "cam_chest.mp4")
            self.video_writers["chest"] = cv2.VideoWriter(path, fourcc, RECORD_FPS, (640, 480))
            
        if cam_left_wrist and cam_left_wrist.available:
            path = str(self.episode_dir / "cam_left_wrist.mp4")
            self.video_writers["left_wrist"] = cv2.VideoWriter(path, fourcc, RECORD_FPS, (640, 480))
            
        if cam_right_wrist and cam_right_wrist.available:
            path = str(self.episode_dir / "cam_right_wrist.mp4")
            self.video_writers["right_wrist"] = cv2.VideoWriter(path, fourcc, RECORD_FPS, (640, 480))
        
        self.is_recording = True
        print(f"⏺️ Recording Started: {ep_name}")
        
    def add_frame(self, action, state, img_chest=None, img_left_wrist=None, img_right_wrist=None):
        if not self.is_recording: return
        
        self.actions.append(action.copy())
        self.states.append(state.copy())
        self.timestamps.append(time.time())
        self.frame_count += 1
        
        # Write video frames
        if "chest" in self.video_writers and img_chest is not None:
            self.video_writers["chest"].write(img_chest)
        if "left_wrist" in self.video_writers and img_left_wrist is not None:
            self.video_writers["left_wrist"].write(img_left_wrist)
        if "right_wrist" in self.video_writers and img_right_wrist is not None:
            self.video_writers["right_wrist"].write(img_right_wrist)
        
        # Print progress every 30 frames (~1 sec)
        if self.frame_count % RECORD_FPS == 0:
            elapsed = time.time() - self.start_time
            print(f"  🎥 Recording... {self.frame_count} frames ({elapsed:.1f}s)")
        
    def stop_episode(self):
        if not self.is_recording: return
        
        elapsed = time.time() - self.start_time
        print(f"⏹️ Stopping Recording... ({self.frame_count} frames, {elapsed:.1f}s)")
        
        # Save numpy arrays
        if self.frame_count > 0:
            np.save(str(self.episode_dir / "actions.npy"), np.array(self.actions, dtype=np.float32))
            np.save(str(self.episode_dir / "states.npy"), np.array(self.states, dtype=np.float32))
            np.save(str(self.episode_dir / "timestamps.npy"), np.array(self.timestamps, dtype=np.float64))
            
            # Save metadata
            import json
            metadata = {
                "fps": RECORD_FPS,
                "num_frames": self.frame_count,
                "duration_sec": elapsed,
                "start_time": datetime.fromtimestamp(self.start_time).isoformat(),
                "action_dim": 14,
                "state_dim": 14,
                "cameras": list(self.video_writers.keys()),
            }
            with open(str(self.episode_dir / "metadata.json"), "w") as f:
                json.dump(metadata, f, indent=2)
        
        # Release video writers
        for name, writer in self.video_writers.items():
            writer.release()
        self.video_writers = {}
        
        self.is_recording = False
        self.episode_idx += 1
        print(f"✅ Saved to: {self.episode_dir}")


    def execute_safe_home_sequence(speed=30):
        def _move_to(qL, qR, step_name):
            print(f"   -> {step_name}")
            qL_deg = [(x * 57.29578 * 1000) for x in qL]
            qR_deg = [(x * 57.29578 * 1000) for x in qR]
            # 150 次 × 0.02 秒 = 3 秒持續發送指令，確保物理手臂到位
            for i in range(150):
                try:
                    # 交替先發左/右，避免 CAN 串列偏差讓同一隻手臂永遠慢半拍
                    if i % 2 == 0:
                        piper_L.MotionCtrl_2(0x01, 0x01, speed)
                        piper_R.MotionCtrl_2(0x01, 0x01, speed)
                        piper_L.JointCtrl(*(int(x) for x in qL_deg))
                        piper_R.JointCtrl(*(int(x) for x in qR_deg))
                    else:
                        piper_R.MotionCtrl_2(0x01, 0x01, speed)
                        piper_L.MotionCtrl_2(0x01, 0x01, speed)
                        piper_R.JointCtrl(*(int(x) for x in qR_deg))
                        piper_L.JointCtrl(*(int(x) for x in qL_deg))
                except: pass
                time.sleep(0.02)
            time.sleep(1.5)  # 等手臂物理到位

        _move_to([0.0]*6, [0.0]*6, "Step 1/3: Moving to Zero Pose [0,0,0,0,0,0]")
        _move_to([-1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], "Step 2/3: Lifting arms to avoid table")
        
        home_R = [1.0, 2.0, -0.6, -0.26, -1.22, -1.7] 
        home_L = [-1.0, 2.0, -0.6, 0.26, -1.22, 1.7]
        _move_to(home_L, home_R, "Step 3/3: Moving to Target Home Pose")

def reset_socketcan(interface, bitrate=1000000):
    """OS 層級重啟 SocketCAN 介面，清除硬體 Bus-Off 錯誤計數"""
    print(f"🔧 Resetting SocketCAN: {interface}...")
    try:
        subprocess.run(["sudo", "ip", "link", "set", interface, "down"],
                       check=False, timeout=5)
        time.sleep(1.0)
        subprocess.run(["sudo", "ip", "link", "set", interface, "up",
                       "type", "can", "bitrate", str(bitrate)],
                       check=True, timeout=5)
        print(f"   ✅ {interface} is back UP")
        time.sleep(0.5)
        return True
    except Exception as e:
        print(f"   ❌ Failed to reset {interface}: {e}")
        return False

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", type=str, default="192.168.1.100", help="IP address of Windows VR PC")
    parser.add_argument("--port", type=str, default="5555", help="ZMQ Port")
    parser.add_argument("--can_left", type=str, default="can1", help="CAN interface name for LEFT arm")
    parser.add_argument("--can_right", type=str, default="can0", help="CAN interface name for RIGHT arm")
    parser.add_argument("--can_base", type=str, default="can2", help="CAN interface name for Scout2 base")
    parser.add_argument("--cam_chest", type=str, default="", help="Serial Number for Chest Camera")
    parser.add_argument("--cam_left", type=str, default="", help="Serial Number for Left Wrist Camera")
    parser.add_argument("--cam_right", type=str, default="", help="Serial Number for Right Wrist Camera")
    args = parser.parse_args()

    # --- ZMQ Subscriber Setup (receive arm + base commands from Windows) ---
    context = zmq.Context()
    socket = context.socket(zmq.SUB)
    socket.setsockopt(zmq.CONFLATE, 1)  # 只保留最新一筆，丟棄舊訊息避免延遲
    socket.connect(f"tcp://{args.host}:{args.port}")
    socket.setsockopt_string(zmq.SUBSCRIBE, "") 
    print(f"📡 Connecting to Windows VR PC at {args.host}:{args.port}...")

    # --- ZMQ Publisher (send vehicle telemetry back to Windows) ---
    socket_vehicle_pub = context.socket(zmq.PUB)
    socket_vehicle_pub.bind("tcp://*:5556")
    print("📡 ZMQ Vehicle Telemetry Publisher on port 5556")

    # --- Cameras Setup ---
    global global_cameras
    cam_chest = RealSenseThread(args.cam_chest, "Chest")
    cam_left_wrist = RealSenseThread(args.cam_left, "Left Wrist")
    cam_right_wrist = RealSenseThread(args.cam_right, "Right Wrist")
    global_cameras['chest'] = cam_chest
    global_cameras['left_wrist'] = cam_left_wrist
    global_cameras['right_wrist'] = cam_right_wrist

    cam_chest.start()
    cam_left_wrist.start()
    cam_right_wrist.start()

    # --- HTTP Streaming Server Setup ---
    http_server = ThreadingHTTPServer(('0.0.0.0', 8000), MJPEGHandler)
    http_thread = threading.Thread(target=http_server.serve_forever, daemon=True)
    http_thread.start()
    print("🚀 HTTP MJPEG Streaming Server running on Port 8000")

    # --- Recorder Setup ---
    recorder = DataRecorder(DATA_DIR)

    # --- Piper Robot Setup ---
    piper_L = None
    piper_R = None
    try:
        # 在啟動 SDK 之前，先強制洗掉上一輪可能留下來的 CAN 錯誤 (Bus-Off)
        print("🧹 Pre-flight: Clearing CAN hardware states...")
        reset_socketcan(args.can_left, 1000000)
        reset_socketcan(args.can_right, 1000000)
        time.sleep(1.0)

        print(f"🔌 Connecting to Left Arm ({args.can_left})...")
        piper_L = C_PiperInterface(can_name=args.can_left, can_auto_init=True)
        piper_L.ConnectPort()
        
        print(f"🔌 Connecting to Right Arm ({args.can_right})...")
        piper_R = C_PiperInterface(can_name=args.can_right, can_auto_init=True)
        piper_R.ConnectPort()
        print("🤖 Dual Piper Arms Connected Successfully!")
    except Exception as e:
        print(f"⚠️ Robot Connection Failed: {e}")
        # 安全關閉已經啟動的 C++ 相機執行緒，防止 core dumped
        if 'cam_chest' in locals() and hasattr(cam_chest, 'stop'): cam_chest.stop()
        if 'cam_left_wrist' in locals() and hasattr(cam_left_wrist, 'stop'): cam_left_wrist.stop()
        if 'cam_right_wrist' in locals() and hasattr(cam_right_wrist, 'stop'): cam_right_wrist.stop()
        time.sleep(1.0)
        sys.exit(1)

    # --- Scout2 Base Setup (with retry) ---
    scout = None
    try:
        from pyagxrobots.pysdkugv import ScoutBase
        print(f"🚗 Connecting to Scout2 Base ({args.can_base})...")
        time.sleep(1.0)  # 等 Piper CAN 完全穩定後再初始化底盤
        scout = ScoutBase(channel=args.can_base)
        
        # EnableCAN 有時會因為 CAN bus 尚未完全就緒而失敗，所以加入重試
        for attempt in range(5):
            try:
                scout.EnableCAN()
                time.sleep(0.3)
                # 嘗試讀取電壓來驗證連線是否真的通了
                test_v = scout.GetBatteryVoltage()
                print(f"✅ Scout2 Base Connected! (Battery: {test_v}V)")
                break
            except Exception as e:
                print(f"   ⏳ Scout2 EnableCAN attempt {attempt+1}/5 failed: {e}")
                time.sleep(1.0)
        else:
            print("⚠️ Scout2 EnableCAN failed after 5 attempts. Base control disabled.")
            scout = None
    except ImportError:
        print("⚠️ pyagxrobots not found. Scout2 base control disabled.")
    except Exception as e:
        print(f"⚠️ Scout2 Connection Failed: {e}. Base control disabled.")
        scout = None

    # State tracking
    is_active = False
    was_recording = False
    last_msg_time = time.time()
    last_vehicle_pub_time = 0
    prev_reset = False 
    reset_in_progress = False  # 防止 B 鍵重複觸發
    last_reset_time = 0        # 冷卻計時器

    # Helper: Read Joint Angles from Piper SDK (returns radians)
    # CORRECT API: GetArmJointMsgs().joint_state.joint_N  (in 0.001 deg)
    # NOT GetArmHighSpdInfoMsgs() which only has speed & effort!
    # Ref: Official piper_ros2 piper_ctrl_single_node.py
    def get_state_rad(piper):
        try:
            joint_msg = piper.GetArmJointMsgs()
            js = joint_msg.joint_state
            # Raw value is in 0.001 degree units → divide by 1000, multiply by π/180
            DEG_TO_RAD = 0.017444  # ≈ π/180 * (1/1000 already in factor)
            angles = [
                js.joint_1 / 1000 * DEG_TO_RAD,
                js.joint_2 / 1000 * DEG_TO_RAD,
                js.joint_3 / 1000 * DEG_TO_RAD,
                js.joint_4 / 1000 * DEG_TO_RAD,
                js.joint_5 / 1000 * DEG_TO_RAD,
                js.joint_6 / 1000 * DEG_TO_RAD,
            ]
            return np.array(angles)
        except Exception as e:
            print(f"⚠️ Failed to read real state: {e}")
            return np.zeros(6)

    # Helper: Check Enable Status
    def check_enable_status(piper_instance, target_state=True, timeout=5.0):
        start_time = time.time()
        while time.time() - start_time < timeout:
            low_spd = piper_instance.GetArmLowSpdInfoMsgs()
            statuses = [
                low_spd.motor_1.foc_status.driver_enable_status,
                low_spd.motor_2.foc_status.driver_enable_status,
                low_spd.motor_3.foc_status.driver_enable_status,
                low_spd.motor_4.foc_status.driver_enable_status,
                low_spd.motor_5.foc_status.driver_enable_status,
                low_spd.motor_6.foc_status.driver_enable_status
            ]
            if target_state:
                if all(statuses): return True
                try: piper_instance.JointConfig(7, 0, 0, 0, 0xAE) # Clear errors before enabling
                except: pass
                piper_instance.EnableArm(7)
                piper_instance.GripperCtrl(0, 1000, 0x01, 0)
            else:
                if not any(statuses): return True
                piper_instance.DisableArm(7)
                piper_instance.GripperCtrl(0, 1000, 0x00, 0)
            time.sleep(0.5)
        return False

    def execute_safe_home_sequence(speed=30):
        def _move_to(qL, qR, step_name):
            print(f"   -> {step_name}")
            qL_deg = [(x * 57.29578 * 1000) for x in qL]
            qR_deg = [(x * 57.29578 * 1000) for x in qR]
            for i in range(150):
                try:
                    if i % 2 == 0:
                        piper_L.MotionCtrl_2(0x01, 0x01, speed)
                        piper_R.MotionCtrl_2(0x01, 0x01, speed)
                        piper_L.JointCtrl(*(int(x) for x in qL_deg))
                        piper_R.JointCtrl(*(int(x) for x in qR_deg))
                    else:
                        piper_R.MotionCtrl_2(0x01, 0x01, speed)
                        piper_L.MotionCtrl_2(0x01, 0x01, speed)
                        piper_R.JointCtrl(*(int(x) for x in qR_deg))
                        piper_L.JointCtrl(*(int(x) for x in qL_deg))
                except: pass
                time.sleep(0.02)
            time.sleep(1.5)

        _move_to([0.0]*6, [0.0]*6, "Step 1/3: Moving to Zero Pose [0,0,0,0,0,0]")
        _move_to([-1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0, 0.0, 0.0], "Step 2/3: Lifting arms to avoid table")
        
        home_R = [1.0, 2.0, -0.6, -0.26, -1.22, -1.7] 
        home_L = [-1.0, 2.0, -0.6, 0.26, -1.22, 1.7]
        _move_to(home_L, home_R, "Step 3/3: Moving to Target Home Pose")

    # Startup Sequence
    print("🔄 Startup: Enabling Motors...")
    ok_L = check_enable_status(piper_L, True)
    ok_R = check_enable_status(piper_R, True)
    
    if not ok_L or not ok_R:
        print("\n" + "!"*60)
        print("❌ CRITICAL: Hardware Authentication Failed!")
        print("   One or both arms are physically unresponsive (MCU crash/CAN deaf).")
        print("   Software resets cannot wake an arm from this state.")
        print(f"   -> Left Arm (can_piper_2):  {'🟢 OK' if ok_L else '🔴 DEAD'}")
        print(f"   -> Right Arm (can_piper_1): {'🟢 OK' if ok_R else '🔴 DEAD'}")
        print("💡 ACTION REQUIRED:")
        print("   Please physically disconnect and reconnect the 24V power")
        print("   cable (Aviation Port) for the RED arm(s), then restart.")
        print("!"*60 + "\n")
        sys.exit(1)

    # Move to Home
    print("🏠 Startup: Executing Safe Home Sequence...")
    execute_safe_home_sequence(speed=30)
    print("✅ Startup Complete.")

    # Main Loop
    last_rec_time = 0
    REC_INTERVAL = 1.0 / 30.0 # 30Hz Recording

    try:
        while True:
            try:
                msg = socket.recv_json(flags=zmq.NOBLOCK)
                last_msg_time = time.time()
                
                action = np.array(msg.get("action", [])) # 14-DOF
                remote_active = msg.get("real_active", False)
                should_record = msg.get("record", False)
                
                if len(action) != 14: continue

                # --- Recording State Machine ---
                if should_record and not was_recording:
                    recorder.start_episode(cam_chest=cam_chest, cam_left_wrist=cam_left_wrist, cam_right_wrist=cam_right_wrist)
                    was_recording = True
                elif not should_record and was_recording:
                    recorder.stop_episode()
                    was_recording = False

                # --- B Key: Motor Reset (深層 SocketCAN 重置) ---
                reset_val = msg.get("reset", False)
                if reset_val and not prev_reset and not reset_in_progress:
                    # 防止重複觸發：鎖定 + 12 秒冷卻
                    if time.time() - last_reset_time < 12.0:
                        pass  # 冷卻中，忽略
                    else:
                        reset_in_progress = True
                        is_active = False
                        print("\n" + "="*55)
                        print("🚨 B BUTTON - DEEP SOCKETCAN RESET")
                        print("="*55)
                        
                        try:
                            # Step 1: 嘗試 SDK 層斷電
                            print("🔌 Step 1/6: Disabling motors...")
                            try: piper_L.DisableArm(7)
                            except: pass
                            try: piper_R.DisableArm(7)
                            except: pass
                            time.sleep(0.3)
                            try:
                                piper_L.JointConfig(7, 0, 0, 0, 0xAE)
                                piper_R.JointConfig(7, 0, 0, 0, 0xAE)
                            except: pass
                            time.sleep(0.5)
                            
                            # Step 2: 銷毀 SDK 物件
                            print("💀 Step 2/6: Destroying SDK objects...")
                            try:
                                del piper_L
                                del piper_R
                            except: pass
                            time.sleep(0.5)
                            
                            # Step 3: [核心] OS 層級重啟 SocketCAN
                            print("🛠️  Step 3/6: OS-level SocketCAN reset (ip link down/up)...")
                            reset_socketcan(args.can_left, 1000000)
                            reset_socketcan(args.can_right, 1000000)
                            time.sleep(2.0)
                            
                            # Step 4: 建立全新 SDK 連線
                            print(f"🔌 Step 4/6: New SDK on {args.can_left}, {args.can_right}...")
                            piper_L = C_PiperInterface(can_name=args.can_left, can_auto_init=True)
                            piper_L.ConnectPort()
                            piper_R = C_PiperInterface(can_name=args.can_right, can_auto_init=True)
                            piper_R.ConnectPort()
                            time.sleep(1.0)
                            
                            # Step 5: 重新上電
                            print("⚡ Step 5/6: Enabling motors...")
                            ok_L = check_enable_status(piper_L, True, timeout=8.0)
                            ok_R = check_enable_status(piper_R, True, timeout=8.0)
                            if not ok_L: print("   ❌ Left arm FAILED")
                            if not ok_R: print("   ❌ Right arm FAILED")
                            
                            # Step 6: 安全歸位
                            if ok_L and ok_R:
                                print("🏠 Step 6/6: Homing...")
                                execute_safe_home_sequence(speed=30)
                                print("\n" + "="*55)
                                print("✅ DEEP RESET COMPLETE")
                                print("="*55 + "\n")
                            else:
                                print("\n" + "="*55)
                                print("⚠️  PARTIAL - Need physical power cycle")
                                print("="*55 + "\n")
                                
                        except Exception as e:
                            print(f"💥 Reset error: {e}")
                            try:
                                piper_L = C_PiperInterface(can_name=args.can_left, can_auto_init=True)
                                piper_L.ConnectPort()
                                piper_R = C_PiperInterface(can_name=args.can_right, can_auto_init=True)
                                piper_R.ConnectPort()
                            except: pass
                        
                        last_reset_time = time.time()
                        reset_in_progress = False
                prev_reset = reset_val

                # --- X Key: State Transition ---
                if remote_active and not is_active:
                    print("🟢 VR Control ACTIVATED")
                    is_active = True
                elif not remote_active and is_active:
                    print("⏸️ VR Control PAUSED → Executing Safe Home Sequence...")
                    is_active = False
                    # Move to Home Position
                    execute_safe_home_sequence(speed=30)
                    print("🏠 Home Pose Reached.")

                # --- Control & Record ---
                if is_active:
                    # Parse Action (Sim -> 14-DOF)
                    q_l = action[0:6]
                    g_l_val = action[6]
                    q_r = action[7:13]
                    g_r_val = action[13]
                    
                    # 1. Drive Robot
                    try:
                        # Convert radians to 0.001 deg (use .tolist() for Python native int)
                        q_l_deg = (q_l * PIPER_DEG).astype(int).tolist()
                        q_r_deg = (q_r * PIPER_DEG).astype(int).tolist()
                        
                        # Gripper: -0.09 -> 80000 (Open), 0 -> 0 (Closed)
                        g_l_int = int(abs(g_l_val) / 0.09 * 80000) 
                        g_r_int = int(abs(g_r_val) / 0.09 * 80000)

                        piper_L.MotionCtrl_2(0x01, 0x01, 50) 
                        piper_R.MotionCtrl_2(0x01, 0x01, 50)
                        
                        piper_L.JointCtrl(int(q_l_deg[0]), int(q_l_deg[1]), int(q_l_deg[2]), int(q_l_deg[3]), int(q_l_deg[4]), int(q_l_deg[5]))
                        piper_L.GripperCtrl(int(max(0, min(80000, g_l_int))), 1000, 0x01, 0)
                        
                        piper_R.JointCtrl(int(q_r_deg[0]), int(q_r_deg[1]), int(q_r_deg[2]), int(q_r_deg[3]), int(q_r_deg[4]), int(q_r_deg[5]))
                        piper_R.GripperCtrl(int(max(0, min(80000, g_r_int))), 1000, 0x01, 0)
                        
                    except Exception as e:
                        pass
                    
                    # 2. Record (at 30Hz)
                    if was_recording and (time.time() - last_rec_time > REC_INTERVAL):
                        # Read real joint angles from Piper SDK
                        state_l = get_state_rad(piper_L)
                        state_r = get_state_rad(piper_R)
                        full_state = np.concatenate([state_l, [g_l_val], state_r, [g_r_val]])
                        
                        # Get camera images
                        img_c = cam_chest.get_frame()
                        img_l = cam_left_wrist.get_frame()
                        img_r = cam_right_wrist.get_frame()
                        
                        recorder.add_frame(action, full_state, img_c, img_l, img_r)
                        last_rec_time = time.time()
                        
                # --- Drive Scout2 Base ---
                base_vel = msg.get("base_vel", [0, 0])
                if scout and is_active and len(base_vel) == 2:
                    try:
                        scout.SetMotionCommand(linear_vel=float(base_vel[0]), angular_vel=float(base_vel[1]))
                    except Exception as e:
                        pass
                elif scout and not is_active:
                    try:
                        scout.SetMotionCommand(linear_vel=0.0, angular_vel=0.0)
                    except: pass

                # --- Publish Vehicle Telemetry (10 Hz) ---
                if scout and (time.time() - last_vehicle_pub_time > 0.1):
                    try:
                        voltage = scout.GetBatteryVoltage()
                        vehicle_data = {
                            "voltage": float(voltage) if voltage else 0.0,
                            "base_connected": True,
                            "cmd_linear": float(base_vel[0]) if is_active else 0.0,
                            "cmd_angular": float(base_vel[1]) if is_active else 0.0,
                        }
                        socket_vehicle_pub.send_json(vehicle_data)
                        last_vehicle_pub_time = time.time()
                    except Exception:
                        pass

                time.sleep(0.002) # Fast loop for control

            except zmq.Again:
                # No ZMQ message: ensure base is stopped if timeout
                if scout and (time.time() - last_msg_time > 1.0):
                    try:
                        scout.SetMotionCommand(linear_vel=0.0, angular_vel=0.0)
                    except: pass
                time.sleep(0.001)

    except KeyboardInterrupt:
        print("\n🛑 Closing...")
        if was_recording: recorder.stop_episode()
        cam_chest.stop()
        cam_left_wrist.stop()
        cam_right_wrist.stop()
        http_server.shutdown()
        piper_L.DisableArm(7)
        piper_R.DisableArm(7)
        if scout:
            try:
                scout.SetMotionCommand(linear_vel=0.0, angular_vel=0.0)
                print("🚗 Scout2 Base Stopped.")
            except: pass

if __name__ == "__main__":
    main()
