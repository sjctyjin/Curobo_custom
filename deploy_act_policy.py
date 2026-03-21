#!/usr/bin/env python3
"""
ACT Policy Deployment - Isaac Sim Visualizer
=============================================
Loads a trained ACT model, reads a recorded episode (3 videos + states),
runs inference step-by-step, and outputs predicted joint values.

Modes:
  1. --mode save   : Save predicted joints to .npy file (for Isaac Sim replay)
  2. --mode zmq    : Stream predicted joints via ZMQ to Isaac Sim in real-time
  3. --mode viz    : Visualize predicted vs actual joints with video playback

Usage:
  python deploy_act_policy.py --model results/act_run2/checkpoints/last/pretrained_model \
                               --episode recorded_data/episode_0001 \
                               --mode save

  python deploy_act_policy.py --model results/act_run2/checkpoints/last/pretrained_model \
                               --episode recorded_data/episode_0001 \
                               --mode zmq --zmq_port 5555
"""

import argparse
import time
import json
import numpy as np
import cv2
import torch
import torchvision.transforms as T
from pathlib import Path

# ─── RTX 5090 Fix: Monkey-patch MHA to use SDPA ───
import torch.nn as nn
import torch.nn.functional as F

def _sdpa_mha_forward(self, query, key, value, key_padding_mask=None,
                       need_weights=False, attn_mask=None,
                       average_attn_weights=True, is_causal=False):
    if not getattr(self, 'batch_first', False):
        query = query.transpose(0, 1)
        key = key.transpose(0, 1)
        value = value.transpose(0, 1)
    B, T_q, E = query.shape
    _, T_k, _ = key.shape
    head_dim = E // self.num_heads
    if self.in_proj_weight is not None:
        w_q, w_k, w_v = self.in_proj_weight.chunk(3)
        b_q, b_k, b_v = (self.in_proj_bias.chunk(3) if self.in_proj_bias is not None
                          else (None, None, None))
        q = F.linear(query, w_q, b_q)
        k_proj = F.linear(key, w_k, b_k)
        v_proj = F.linear(value, w_v, b_v)
    else:
        q = F.linear(query, self.q_proj_weight)
        k_proj = F.linear(key, self.k_proj_weight)
        v_proj = F.linear(value, self.v_proj_weight)
    q = q.view(B, T_q, self.num_heads, head_dim).transpose(1, 2)
    k_proj = k_proj.view(B, T_k, self.num_heads, head_dim).transpose(1, 2)
    v_proj = v_proj.view(B, T_k, self.num_heads, head_dim).transpose(1, 2)
    sdpa_mask = None
    if key_padding_mask is not None:
        sdpa_mask = torch.zeros(B, 1, 1, T_k, dtype=q.dtype, device=q.device)
        sdpa_mask.masked_fill_(key_padding_mask.unsqueeze(1).unsqueeze(2), float('-inf'))
    if attn_mask is not None:
        if attn_mask.dtype == torch.bool:
            am = torch.zeros_like(attn_mask, dtype=q.dtype)
            am.masked_fill_(attn_mask, float('-inf'))
            attn_mask = am
        sdpa_mask = attn_mask if sdpa_mask is None else sdpa_mask + attn_mask
    dropout_p = self.dropout if self.training else 0.0
    attn_output = F.scaled_dot_product_attention(q, k_proj, v_proj,
        attn_mask=sdpa_mask, dropout_p=dropout_p, is_causal=is_causal)
    attn_output = attn_output.transpose(1, 2).contiguous().view(B, T_q, E)
    attn_output = self.out_proj(attn_output)
    if not getattr(self, 'batch_first', False):
        attn_output = attn_output.transpose(0, 1)
    return attn_output, None

nn.MultiheadAttention.forward = _sdpa_mha_forward
# ─── End RTX 5090 Fix ───

from lerobot.policies.act.modeling_act import ACTPolicy


def load_model(model_path, device="cuda"):
    """Load trained ACT policy."""
    print(f"📦 Loading model from {model_path}...")
    policy = ACTPolicy.from_pretrained(model_path)
    policy.eval()
    policy.to(device)
    print(f"   ✅ Model loaded on {device}")
    print(f"   Input: {list(policy.config.input_features.keys())}")
    print(f"   Output: {list(policy.config.output_features.keys())}")
    print(f"   Chunk size: {policy.config.chunk_size}")
    return policy


def load_episode(episode_dir):
    """Load a recorded episode (videos + states)."""
    ep = Path(episode_dir)
    print(f"\n📂 Loading episode from {ep}...")

    states = np.load(ep / "states.npy")
    actions = np.load(ep / "actions.npy")
    print(f"   States: {states.shape}, Actions: {actions.shape}")

    # Open video captures
    cam_names = ["chest", "left_wrist", "right_wrist"]
    # Try different naming conventions
    caps = {}
    for name in cam_names:
        for fname in [f"{name}.mp4", f"cam_{name}.mp4"]:
            path = ep / fname
            if path.exists():
                caps[name] = cv2.VideoCapture(str(path))
                print(f"   ✅ Opened {fname}")
                break
        if name not in caps:
            print(f"   ⚠️ Missing video for {name}")

    return states, actions, caps, cam_names


def read_frame(caps, cam_names, frame_idx):
    """Read a frame from all cameras at the given index."""
    frames = {}
    for name in cam_names:
        if name in caps:
            caps[name].set(cv2.CAP_PROP_POS_FRAMES, frame_idx)
            ret, frame = caps[name].read()
            if ret:
                frames[name] = frame
            else:
                frames[name] = np.zeros((480, 640, 3), dtype=np.uint8)
        else:
            frames[name] = np.zeros((480, 640, 3), dtype=np.uint8)
    return frames


def prepare_observation(frames, state, stats, device="cuda"):
    """Convert raw frames + state into model input batch."""
    # ImageNet normalization
    normalize = T.Normalize(mean=[0.485, 0.456, 0.406],
                            std=[0.229, 0.224, 0.225])

    batch = {}

    # Process images: BGR(OpenCV) → RGB → (C,H,W) float [0,1] → normalize
    for name, frame in frames.items():
        img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        img = torch.from_numpy(img).float().permute(2, 0, 1) / 255.0  # (C,H,W)
        img = normalize(img)
        batch[f"observation.images.{name}"] = img.unsqueeze(0).to(device)

    # Process state: normalize with dataset stats
    state_tensor = torch.tensor(state, dtype=torch.float32)
    if stats is not None and "observation.state" in stats:
        s_mean = torch.tensor(stats["observation.state"]["mean"], dtype=torch.float32)
        s_std = torch.tensor(stats["observation.state"]["std"], dtype=torch.float32)
        s_std = torch.clamp(s_std, min=1e-6)
        state_tensor = (state_tensor - s_mean) / s_std
    batch["observation.state"] = state_tensor.unsqueeze(0).to(device)

    return batch


def denormalize_action(action, stats):
    """Convert normalized action back to joint angles."""
    if stats is not None and "action" in stats:
        a_mean = np.array(stats["action"]["mean"], dtype=np.float32)
        a_std = np.array(stats["action"]["std"], dtype=np.float32)
        a_std = np.clip(a_std, 1e-6, None)
        action = action * a_std + a_mean
    return action


def load_stats(model_path):
    """Load dataset stats from the model's training data cache."""
    # Try to load stats from the HF cache or local dataset
    cache_paths = [
        Path.home() / ".cache/huggingface/lerobot/JIMMAO/my_first_dataset/meta/stats.json",
        Path("my_first_dataset/meta/stats.json"),
    ]
    for p in cache_paths:
        if p.exists():
            import json
            with open(p) as f:
                stats = json.load(f)
            print(f"   📊 Loaded stats from {p}")
            return stats
    print("   ⚠️ No stats.json found, actions will NOT be denormalized")
    return None


def mode_save(policy, episode_dir, output_path, device, stats):
    """Run inference on episode and save predicted joints to .npy"""
    states, actions, caps, cam_names = load_episode(episode_dir)
    total = len(states)
    predicted_actions = []
    chunk_size = policy.config.chunk_size

    print(f"\n🚀 Running inference on {total} frames (chunk_size={chunk_size})...")
    policy.reset()

    for i in range(total):
        frames = read_frame(caps, cam_names, i)
        batch = prepare_observation(frames, states[i], stats, device)

        with torch.no_grad():
            action = policy.select_action(batch)

        # action shape: (1, action_dim) — first step of the chunk
        pred = action[0].cpu().numpy()
        pred = denormalize_action(pred, stats)
        predicted_actions.append(pred)

        if (i + 1) % 100 == 0:
            print(f"   Frame {i+1}/{total}")

    predicted_actions = np.array(predicted_actions)
    np.save(output_path, predicted_actions)
    print(f"\n✅ Saved {predicted_actions.shape} predicted actions to {output_path}")
    print(f"   Format: [L_j1, L_j2, L_j3, L_j4, L_j5, L_j6, L_grip, R_j1, R_j2, R_j3, R_j4, R_j5, R_j6, R_grip]")

    # Also save actual for comparison
    actual_path = str(output_path).replace(".npy", "_actual.npy")
    np.save(actual_path, actions)
    print(f"   Saved actual actions to {actual_path}")

    for cap in caps.values():
        cap.release()


def mode_zmq(policy, episode_dir, zmq_port, fps, device, stats):
    """Run inference and stream joints via ZMQ to Isaac Sim."""
    try:
        import zmq
    except ImportError:
        print("❌ pyzmq not found. Install: pip install pyzmq")
        return

    states, actions, caps, cam_names = load_episode(episode_dir)
    total = len(states)

    # Setup ZMQ publisher
    context = zmq.Context()
    socket = context.socket(zmq.PUB)
    socket.bind(f"tcp://*:{zmq_port}")
    print(f"\n📡 ZMQ Publisher ready on port {zmq_port}")
    print(f"   Isaac Sim should subscribe to tcp://<this_ip>:{zmq_port}")
    print(f"   Streaming at {fps} FPS. Press Ctrl+C to stop.\n")
    time.sleep(1)  # Let subscribers connect

    policy.reset()
    delay = 1.0 / fps

    try:
        for i in range(total):
            t0 = time.time()

            frames = read_frame(caps, cam_names, i)
            batch = prepare_observation(frames, states[i], stats, device)

            with torch.no_grad():
                action = policy.select_action(batch)

            pred = action[0].cpu().numpy()
            pred = denormalize_action(pred, stats)

            # Send via ZMQ in the same format as robot_panel_server
            msg = {
                "action": pred.tolist(),
                "real_active": True,
                "record": False,
                "reset": False,
                "time": time.time(),
                "frame": i,
                "source": "act_policy"
            }
            socket.send_json(msg)

            elapsed = time.time() - t0
            if elapsed < delay:
                time.sleep(delay - elapsed)

            if (i + 1) % 30 == 0:
                print(f"   Frame {i+1}/{total} | "
                      f"L:[{pred[0]:.2f} {pred[1]:.2f} {pred[2]:.2f}] "
                      f"R:[{pred[7]:.2f} {pred[8]:.2f} {pred[9]:.2f}]")

    except KeyboardInterrupt:
        print("\n⏹ Stopped by user")

    socket.close()
    context.term()
    for cap in caps.values():
        cap.release()


def mode_viz(policy, episode_dir, fps, device, stats):
    """Visualize predicted vs actual joints with video playback."""
    states, actions, caps, cam_names = load_episode(episode_dir)
    total = len(states)

    print(f"\n🎮 Visual Inference Mode — {total} frames at {fps} FPS")
    print("   [SPACE] Pause/Resume  [Q] Quit  [A/D] Step when paused\n")

    cv2.namedWindow("ACT Policy Deploy", cv2.WINDOW_NORMAL)
    cv2.resizeWindow("ACT Policy Deploy", 1600, 700)

    policy.reset()
    delay = int(1000 / fps)
    frame_idx = 0
    paused = False

    while 0 <= frame_idx < total:
        frames = read_frame(caps, cam_names, frame_idx)
        batch = prepare_observation(frames, states[frame_idx], stats, device)

        with torch.no_grad():
            action = policy.select_action(batch)

        pred = action[0].cpu().numpy()
        pred = denormalize_action(pred, stats)
        actual = actions[frame_idx]

        # Build display
        display_frames = []
        for name in cam_names:
            f = frames[name].copy()
            cv2.putText(f, name, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            display_frames.append(f)
        display = np.hstack(display_frames)

        # Draw joint info
        y = display.shape[0] - 150
        lh = 22
        cv2.putText(display, f"Frame: {frame_idx}/{total-1}", (10, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)

        y += lh
        cv2.putText(display, f"Pred  L: [{pred[0]:.2f} {pred[1]:.2f} {pred[2]:.2f} {pred[3]:.2f} {pred[4]:.2f} {pred[5]:.2f} {pred[6]:.2f}]",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
        y += lh
        cv2.putText(display, f"Actual L: [{actual[0]:.2f} {actual[1]:.2f} {actual[2]:.2f} {actual[3]:.2f} {actual[4]:.2f} {actual[5]:.2f} {actual[6]:.2f}]",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        y += lh
        cv2.putText(display, f"Pred  R: [{pred[7]:.2f} {pred[8]:.2f} {pred[9]:.2f} {pred[10]:.2f} {pred[11]:.2f} {pred[12]:.2f} {pred[13]:.2f}]",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
        y += lh
        cv2.putText(display, f"Actual R: [{actual[7]:.2f} {actual[8]:.2f} {actual[9]:.2f} {actual[10]:.2f} {actual[11]:.2f} {actual[12]:.2f} {actual[13]:.2f}]",
                    (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

        # Error
        y += lh
        err = np.mean(np.abs(pred - actual))
        cv2.putText(display, f"MAE: {err:.4f} rad", (10, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)

        if paused:
            cv2.putText(display, "PAUSED", (display.shape[1]//2-60, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)

        cv2.imshow("ACT Policy Deploy", display)

        wait_time = 0 if paused else delay
        key = cv2.waitKey(wait_time) & 0xFF
        if key == ord('q') or key == 27:
            break
        elif key == ord(' '):
            paused = not paused
        elif key == ord('a') and paused:
            frame_idx = max(0, frame_idx - 1)
        elif key == ord('d') and paused:
            frame_idx = min(total - 1, frame_idx + 1)
        elif not paused:
            frame_idx += 1

    for cap in caps.values():
        cap.release()
    cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description="Deploy ACT policy for Isaac Sim")
    parser.add_argument("--model", type=str, required=True,
                        help="Path to pretrained_model directory")
    parser.add_argument("--episode", type=str, required=True,
                        help="Path to recorded episode folder (with videos + states.npy)")
    parser.add_argument("--mode", choices=["save", "zmq", "viz"], default="save",
                        help="Deployment mode: save/zmq/viz")
    parser.add_argument("--output", type=str, default="predicted_actions.npy",
                        help="Output file for 'save' mode")
    parser.add_argument("--zmq_port", type=int, default=5555,
                        help="ZMQ port for 'zmq' mode")
    parser.add_argument("--fps", type=int, default=30,
                        help="Inference FPS")
    parser.add_argument("--device", type=str, default="cuda",
                        help="Device: cuda or cpu")
    args = parser.parse_args()

    stats = load_stats(args.model)
    policy = load_model(args.model, args.device)

    if args.mode == "save":
        mode_save(policy, args.episode, args.output, args.device, stats)
    elif args.mode == "zmq":
        mode_zmq(policy, args.episode, args.zmq_port, args.fps, args.device, stats)
    elif args.mode == "viz":
        mode_viz(policy, args.episode, args.fps, args.device, stats)


if __name__ == "__main__":
    main()
