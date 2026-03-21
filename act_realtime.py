#!/usr/bin/env python3
"""
ACT Policy Real-Time Deployment on Dual Piper Arms
====================================================
Reads 3 RealSense cameras + current joint states from real Piper arms,
runs ACT model inference (with RTX 5090 SDPA patch), and sends predicted
joints directly to the Piper arms via CAN bus.

Architecture:
  [3x RealSense] + [Piper Joint State] → ACT Model → EMA Smooth → Piper Arms

Usage:
  python act_realtime.py \
    --onnx act_policy_50k.onnx \
    --stats stats.json \
    --can_left can1 --can_right can0 \
    --cam_chest <serial> --cam_left <serial> --cam_right <serial>

Safety:
  - Press SPACE to toggle active/pause
  - Press Q or Ctrl+C for emergency stop
  - Arms go to Home Pose on pause and exit
"""

import argparse
import time
import sys
import threading
import json
import numpy as np
import cv2
import onnxruntime as ort
from pathlib import Path

# ─── RTX 5090 Fix: Monkey-patch MHA to use SDPA ───
# Remove PyTorch/LeRobot imports for inference (lighter weight)
# import torch
# import torch.nn as nn
# import torch.nn.functional as F
# import torchvision.transforms as T

# def _sdpa_mha_forward(self, query, key, value, key_padding_mask=None,
#                        need_weights=False, attn_mask=None,
#                        average_attn_weights=True, is_causal=False):
#     if not getattr(self, 'batch_first', False):
#         query = query.transpose(0, 1)
#         key = key.transpose(0, 1)
#         value = value.transpose(0, 1)
#     B, T_q, E = query.shape
#     _, T_k, _ = key.shape
#     head_dim = E // self.num_heads
#     if self.in_proj_weight is not None:
#         w_q, w_k, w_v = self.in_proj_weight.chunk(3)
#         b_q, b_k, b_v = (self.in_proj_bias.chunk(3) if self.in_proj_bias is not None
#                           else (None, None, None))
#         q = F.linear(query, w_q, b_q)
#         k_proj = F.linear(key, w_k, b_k)
#         v_proj = F.linear(value, w_v, b_v)
#     else:
#         q = F.linear(query, self.q_proj_weight)
#         k_proj = F.linear(key, self.k_proj_weight)
#         v_proj = F.linear(value, self.v_proj_weight)
#     q = q.view(B, T_q, self.num_heads, head_dim).transpose(1, 2)
#     k_proj = k_proj.view(B, T_k, self.num_heads, head_dim).transpose(1, 2)
#     v_proj = v_proj.view(B, T_k, self.num_heads, head_dim).transpose(1, 2)
#     sdpa_mask = None
#     if key_padding_mask is not None:
#         sdpa_mask = torch.zeros(B, 1, 1, T_k, dtype=q.dtype, device=q.device)
#         sdpa_mask.masked_fill_(key_padding_mask.unsqueeze(1).unsqueeze(2), float('-inf'))
#     if attn_mask is not None:
#         if attn_mask.dtype == torch.bool:
#             am = torch.zeros_like(attn_mask, dtype=q.dtype)
#             am.masked_fill_(attn_mask, float('-inf'))
#             attn_mask = am
#         sdpa_mask = attn_mask if sdpa_mask is None else sdpa_mask + attn_mask
#     dropout_p = self.dropout if self.training else 0.0
#     attn_output = F.scaled_dot_product_attention(q, k_proj, v_proj,
#         attn_mask=sdpa_mask, dropout_p=dropout_p, is_causal=is_causal)
#     attn_output = attn_output.transpose(1, 2).contiguous().view(B, T_q, E)
#     attn_output = self.out_proj(attn_output)
#     if not getattr(self, 'batch_first', False):
#         attn_output = attn_output.transpose(0, 1)
#     return attn_output, None

# nn.MultiheadAttention.forward = _sdpa_mha_forward
# print("🔧 RTX 5090 SDPA patch applied")
# ─── End Fix ───

# from lerobot.policies.act.modeling_act import ACTPolicy

# Optimize PyTorch inference
# torch.backends.cudnn.benchmark = True
# torch.backends.cuda.matmul.allow_tf32 = True
# torch.backends.cudnn.allow_tf32 = True

# ─── RealSense Camera Thread (from lerobot_bridge.py) ───
try:
    import pyrealsense2 as rs
except ImportError:
    print("❌ pyrealsense2 not found. Install: pip install pyrealsense2")
    sys.exit(1)

try:
    from piper_sdk import C_PiperInterface
except ImportError:
    print("❌ piper_sdk not found. Install: pip install piper_sdk")
    sys.exit(1)


class RealSenseThread:
    def __init__(self, serial_no, name, width=640, height=480, fps=30):
        self.serial = serial_no
        self.name = name
        self.width, self.height, self.fps = width, height, fps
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
            config = rs.config()
            config.enable_device(self.serial)
            config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
            self.pipeline.start(config)
            self.running = True
            self.available = True
            self.thread = threading.Thread(target=self._update, daemon=True)
            self.thread.start()
            print(f"📷 Camera [{self.name}] Started (Serial: {self.serial})")
        except Exception as e:
            print(f"⚠️ Camera [{self.name}] Failed: {e}")
            self.available = False

    def _update(self):
        while self.running:
            try:
                # Use a very short timeout and empty the queue to get the absolute latest frame
                frames = self.pipeline.wait_for_frames(timeout_ms=100)
                color_frame = frames.get_color_frame()
                if not color_frame: continue
                img = np.asanyarray(color_frame.get_data())
                with self.lock:
                    self.latest_frame = img.copy()
            except Exception:
                pass

    def get_frame(self):
        with self.lock:
            # Removed .copy() to save 5-10ms per camera
            return self.latest_frame

    def stop(self):
        self.running = False
        if self.thread: self.thread.join(timeout=1.0)
        try:
            if self.pipeline: self.pipeline.stop()
        except: pass


# ─── Piper Helpers (from lerobot_bridge.py) ───
PIPER_DEG = 180.0 / np.pi * 1000


def get_state_rad(piper):
    """Read 6 joint angles from Piper (returns radians)."""
    try:
        joint_msg = piper.GetArmJointMsgs()
        js = joint_msg.joint_state
        DEG_TO_RAD = 0.017444
        return np.array([
            js.joint_1 / 1000 * DEG_TO_RAD,
            js.joint_2 / 1000 * DEG_TO_RAD,
            js.joint_3 / 1000 * DEG_TO_RAD,
            js.joint_4 / 1000 * DEG_TO_RAD,
            js.joint_5 / 1000 * DEG_TO_RAD,
            js.joint_6 / 1000 * DEG_TO_RAD,
        ])
    except Exception as e:
        print(f"⚠️ Read state failed: {e}")
        return np.zeros(6)


def check_enable_status(piper, target=True, timeout=5.0):
    start = time.time()
    while time.time() - start < timeout:
        low_spd = piper.GetArmLowSpdInfoMsgs()
        statuses = [getattr(low_spd, f"motor_{i}").foc_status.driver_enable_status for i in range(1, 7)]
        if target and all(statuses): return True
        if not target and not any(statuses): return True
        if target:
            piper.EnableArm(7)
            piper.GripperCtrl(0, 1000, 0x01, 0)
        else:
            piper.DisableArm(7)
        time.sleep(0.5)
    return False


def send_joints(piper_L, piper_R, action, speed=50):
    """Send 14-DOF action to both arms (Joint Control Only)."""
    q_l = action[0:6]
    g_l = action[6]
    q_r = action[7:13]
    g_r = action[13]

    q_l_deg = (q_l * PIPER_DEG).astype(int).tolist()
    q_r_deg = (q_r * PIPER_DEG).astype(int).tolist()
    g_l_int = int(abs(g_l) / 0.09 * 80000)
    g_r_int = int(abs(g_r) / 0.09 * 80000)

    # Send only joint commands in high-frequency loop
    piper_L.JointCtrl(*q_l_deg)
    piper_L.GripperCtrl(int(max(0, min(80000, g_l_int))), 1000, 0x01, 0)
    piper_R.JointCtrl(*q_r_deg)
    piper_R.GripperCtrl(int(max(0, min(80000, g_r_int))), 1000, 0x01, 0)


# ─── Model Helpers ───
def load_stats(stats_path=""):
    """Load dataset stats for normalization."""
    paths = []
    if stats_path:
        paths.append(Path(stats_path))
    paths.extend([
        Path.home() / ".cache/huggingface/lerobot/JIMMAO/my_first_dataset/meta/stats.json",
        Path("my_first_dataset/meta/stats.json"),
        Path("stats.json"),
    ])
    for p in paths:
        if p.exists():
            with open(p) as f:
                return json.load(f)
    return None


def prepare_observation(img_chest, img_left, img_right, state_14, stats):
    """Convert camera frames + state → ONNX input dict (numpy)."""
    # ImageNet normalization params (Pre-computed to avoid overhead)
    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32).reshape(1, 3, 1, 1)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32).reshape(1, 3, 1, 1)

    batch = {}
    cam_inputs = [("chest", img_chest), ("left", img_left), ("right", img_right)]

    for name, frame in cam_inputs:
        if frame is None:
            frame = np.zeros((480, 640, 3), dtype=np.uint8)
        
        # BGR(OpenCV) → RGB + HWC → CHW (Optimized)
        img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        img = img.astype(np.float32).transpose(2, 0, 1) # (C,H,W)
        img = img[np.newaxis, ...] / 255.0 # (1,C,H,W)
        # Global normalization
        img = (img - mean) / std
        batch[f"cam_{name}"] = img

    # Process state: normalize
    state_arr = np.array(state_14, dtype=np.float32)
    if stats and "observation.state" in stats:
        s_mean = np.array(stats["observation.state"]["mean"], dtype=np.float32)
        s_std = np.array(stats["observation.state"]["std"], dtype=np.float32)
        s_std = np.clip(s_std, 1e-6, None)
        state_arr = (state_arr - s_mean) / s_std
    
    batch["state"] = state_arr[np.newaxis, ...]
    return batch


def denormalize_action(action, stats):
    if stats and "action" in stats:
        a_mean = np.array(stats["action"]["mean"], dtype=np.float32)
        a_std = np.clip(np.array(stats["action"]["std"], dtype=np.float32), 1e-6, None)
        action = action * a_std + a_mean
    return action


def main():
    parser = argparse.ArgumentParser(description="ACT Policy Real-Time ONNX Deployment")
    parser.add_argument("--onnx", type=str, required=True, help="Path to exported .onnx model")
    parser.add_argument("--stats", type=str, default="stats.json", help="Path to stats.json")
    parser.add_argument("--can_left", type=str, default="can1", help="CAN interface for left arm")
    parser.add_argument("--can_right", type=str, default="can0", help="CAN interface for right arm")
    parser.add_argument("--cam_chest", type=str, default="", help="RealSense serial: chest")
    parser.add_argument("--cam_left", type=str, default="", help="RealSense serial: left wrist")
    parser.add_argument("--cam_right", type=str, default="", help="RealSense serial: right wrist")
    parser.add_argument("--fps", type=int, default=30, help="Inference frequency")
    parser.add_argument("--smooth", type=float, default=0.3, help="EMA alpha (0=max smooth, 1=raw)")
    parser.add_argument("--speed", type=int, default=50, help="Piper motion speed (1-100)")
    parser.add_argument("--device", type=str, default="cuda", help="cuda or cpu")
    args = parser.parse_args()

    print("=" * 60)
    print("  ACT Policy Real-Time Deployment")
    print("  Press SPACE to Start/Pause  |  Q to Emergency Stop")
    print("=" * 60)

    # 1. Load Statistics
    stats = load_stats(args.stats)
    if stats is None:
        print("\n❌ FATAL ERROR: stats.json NOT FOUND!")
        print("   LeRobot requires stats.json to normalize camera/joint inputs and denormalize outputs.")
        print("   Running without it causes the model to output raw normalized tensors (e.g. -1.0), ")
        print("   which are interpreted as massive negative joint angles (Out of Range!).")
        print("   -> Please copy stats.json from your 5090 RTX training PC.")
        print("   -> Run with: python act_realtime.py --model ... --stats ./stats.json ...")
        sys.exit(1)
    
    # 2. Load ONNX Model
    print(f"\n📦 Loading ONNX model: {args.onnx}...")
    providers = ['CUDAExecutionProvider', 'CPUExecutionProvider'] if args.device == "cuda" else ['CPUExecutionProvider']
    try:
        ort_session = ort.InferenceSession(args.onnx, providers=providers)
        print(f"   ✅ ONNX Model loaded on {ort_session.get_providers()[0]}")
    except Exception as e:
        print(f"❌ Failed to load ONNX model: {e}")
        sys.exit(1)
    
    input_names = [i.name for i in ort_session.get_inputs()]
    output_names = [o.name for o in ort_session.get_outputs()]
    print(f"   Input names: {input_names}")
    print(f"   Output names: {output_names}")
    print(f"   ✅ Model ready on {args.device}")

    # ── Cameras ──
    print("\n📷 Starting cameras...")
    cam_chest = RealSenseThread(args.cam_chest, "Chest")
    cam_left = RealSenseThread(args.cam_left, "Left Wrist")
    cam_right = RealSenseThread(args.cam_right, "Right Wrist")
    cam_chest.start()
    cam_left.start()
    cam_right.start()
    time.sleep(1.0)  # Let cameras warm up

    # ── Robot ──
    print("\n🤖 Connecting to Piper arms...")
    piper_L = C_PiperInterface(can_name=args.can_left, can_auto_init=True)
    piper_L.ConnectPort()
    piper_R = C_PiperInterface(can_name=args.can_right, can_auto_init=True)
    piper_R.ConnectPort()

    print("🔄 Enabling motors...")
    check_enable_status(piper_L, True)
    check_enable_status(piper_R, True)

    # Home pose
    home_q_L = np.array([-0.2, 1.0, -1.2, 0.0, 0.35, 0.0])
    home_q_R = np.array([0.2, 1.0, -1.2, 0.0, 0.35, 0.0])
    home_grip = -0.04
    home_action = np.concatenate([home_q_L, [home_grip], home_q_R, [home_grip]])

    print("🏠 Moving to Home Pose...")
    # Attempt to move to home multiple times to ensure command is received
    for i in range(30):
        try:
            send_joints(piper_L, piper_R, home_action, speed=30)
            if i % 10 == 0: print(f"   Home command sent ({i}/30)...")
        except:
            pass
        time.sleep(0.02)
    print("✅ Initialization finished. Ready for user input!")

    # ── Main Loop ──
    active = False
    smoothed_q = None
    alpha = max(0.0, min(1.0, args.smooth))
    delay = 1.0 / args.fps
    step_count = 0
    # policy.reset() # Not needed for ONNX
    
    # Track time across batches
    last_30_time = time.time()

    # OpenCV display window
    cv2.namedWindow("ACT Deploy", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("ACT Deploy", 1200, 350)
    try:
        cv2.setWindowProperty("ACT Deploy", cv2.WND_PROP_TOPMOST, 1)
    except:
        pass

    try:
        while True:
            t0 = time.time()

            # ── Read current status ──
            # Only read robot state if active to prevent blocking during pause
            if active:
                state_l = get_state_rad(piper_L)
                state_r = get_state_rad(piper_R)
                grip_l = smoothed_q[6] if smoothed_q is not None else home_grip
                grip_r = smoothed_q[13] if smoothed_q is not None else home_grip
                current_state = np.concatenate([state_l, [grip_l], state_r, [grip_r]])
            
            # ── Read cameras ──
            img_c = cam_chest.get_frame()
            img_l = cam_left.get_frame()
            img_r = cam_right.get_frame()

            # ── Inference + Control ──
            if active:
                # Prepare observation
                t_prep_start = time.time()
                batch = prepare_observation(img_c, img_l, img_r, current_state, stats)
                t_prep = time.time() - t_prep_start

                # Inference
                t_infer_start = time.time()
                ort_outs = ort_session.run(output_names, batch)
                action = ort_outs[0][0, 0]
                t_infer = time.time() - t_infer_start

                # Denormalize
                action = denormalize_action(action, stats)

                # EMA Smoothing
                if smoothed_q is None:
                    smoothed_q = action.copy()
                else:
                    smoothed_q = alpha * action + (1.0 - alpha) * smoothed_q

                # Send to robot
                try:
                    send_joints(piper_L, piper_R, smoothed_q, speed=args.speed)
                except Exception as e:
                    print(f"⚠️ Send failed: {e}")

                step_count += 1
                if step_count % 30 == 0:
                    fps_real = 30.0 / (time.time() - last_30_time)
                    last_30_time = time.time()
                    print(f"\n🚀 Step {step_count} | Infer: {t_infer*1000:.1f}ms | FPS: {fps_real:.1f}")

            # ── Visualization ──
            # Skip heavy display if it's lagging, but keep window alive for key input
            if step_count % 2 == 0 or not active:
                display_frames = []
                for name, img in [("chest", img_c), ("left", img_l), ("right", img_r)]:
                    if img is not None:
                        f = img # No copy for speed
                    else:
                        f = np.zeros((480, 640, 3), dtype=np.uint8)
                    display_frames.append(f)
                display = np.hstack(display_frames)
                
                status_text = "🟢 ACTIVE" if active else f"⏸ PAUSED (SPACE to Start)"
                cv2.putText(display, status_text, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0) if active else (0, 0, 255), 3)
                cv2.imshow("ACT Deploy", display)

            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == 27:
                print("\n🛑 Emergency Stop!")
                break
            elif key == ord(' '):
                active = not active
                print(f"\nDEBUG: Space pressed! Status: {'ACTIVE' if active else 'PAUSED'}")
                if active:
                    print("🟢 ACT ACTIVATED — Robot will move!")
                    # Set speed once when activated
                    piper_L.MotionCtrl_2(0x01, 0x01, args.speed)
                    piper_R.MotionCtrl_2(0x01, 0x01, args.speed)
                    smoothed_q = None
                    step_count = 0
                else:
                    print("⏸ PAUSED — Returning to Home...")
                    # Return to initial pose mode
                    piper_L.MotionCtrl_2(0x01, 0x01, 30)
                    piper_R.MotionCtrl_2(0x01, 0x01, 30)
                    for _ in range(20):
                        send_joints(piper_L, piper_R, home_action, speed=30)
                        time.sleep(0.01)
                    print("🏠 Home.")

            # Heartbeat
            if not active and int(time.time() * 2) % 2 == 0:
                print(".", end="", flush=True)
                time.sleep(0.2)
            
            # ── Throttle ──
            elapsed = time.time() - t0
            if elapsed < delay:
                time.sleep(delay - elapsed)
            elif active and elapsed > delay * 1.5:
                # Warning if we are dropping below target FPS significantly
                print(f"  ⚠️ Warning: Loop took {elapsed*1000:.1f}ms (target {delay*1000:.1f}ms). FPS dropping!")

    except KeyboardInterrupt:
        print("\n🛑 Ctrl+C — Stopping...")

    # ── Cleanup ──
    print("🏠 Moving to Home Pose...")
    for _ in range(50):
        try:
            send_joints(piper_L, piper_R, home_action, speed=30)
        except: pass
        time.sleep(0.02)

    print("🔌 Disabling motors...")
    piper_L.DisableArm(7)
    piper_R.DisableArm(7)

    cam_chest.stop()
    cam_left.stop()
    cam_right.stop()
    cv2.destroyAllWindows()
    print("✅ Shutdown complete.")


if __name__ == "__main__":
    main()
