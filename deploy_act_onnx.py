#!/usr/bin/env python3
"""
ONNX ACT Policy Deployment - Isaac Sim Visualizer
=================================================
Loads a trained ONNX ACT model, reads a recorded episode (3 videos + states),
runs inference step-by-step, and outputs predicted joint values.

Usage:
  python deploy_act_onnx.py --onnx act_policy_50k.onnx \
                            --stats results/act_run_50000step/checkpoints/050000/pretrained_model \
                            --episode recorded_data/episode_0006 \
                            --output predicted_actions_onnx.npy
"""

import argparse
import time
import json
import numpy as np
import cv2
import onnxruntime as ort
import sys
from pathlib import Path


def load_onnx_model(onnx_path, device="cuda"):
    """Load ONNX ACT policy."""
    print(f"📦 Loading ONNX model from {onnx_path}...")
    
    providers = ['CUDAExecutionProvider', 'CPUExecutionProvider'] if device == "cuda" else ['CPUExecutionProvider']
    try:
        session = ort.InferenceSession(onnx_path, providers=providers)
    except Exception as e:
        print(f"❌ Failed to load ONNX model: {e}")
        sys.exit(1)
        
    print(f"   ✅ Model loaded with providers: {session.get_providers()}")
    print(f"   Input Names: {[i.name for i in session.get_inputs()]}")
    print(f"   Output Names: {[o.name for o in session.get_outputs()]}")
    return session


def load_episode(episode_dir):
    """Load a recorded episode (videos + states)."""
    ep = Path(episode_dir)
    print(f"\n📂 Loading episode from {ep}...")

    states = np.load(ep / "states.npy")
    actions = np.load(ep / "actions.npy")
    print(f"   States: {states.shape}, Actions: {actions.shape}")

    cam_names = ["chest", "left_wrist", "right_wrist"]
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


def prepare_observation_onnx(frames, state, stats):
    """Convert raw frames + state into ONNX numpy float32 input batch."""
    # ImageNet normalization params
    mean = np.array([0.485, 0.456, 0.406], dtype=np.float32).reshape(3, 1, 1)
    std = np.array([0.229, 0.224, 0.225], dtype=np.float32).reshape(3, 1, 1)

    batch_inputs = {}

    # Process images: BGR(OpenCV) → RGB → (C,H,W) float [0,1] → normalize
    for name, frame in frames.items():
        # Input name in ONNX is cam_chest, cam_left, cam_right
        onnx_name = f"cam_{name.replace('_wrist', '')}"
        
        img = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        img = img.astype(np.float32).transpose(2, 0, 1) / 255.0  # (C,H,W)
        img = (img - mean) / std
        batch_inputs[onnx_name] = np.expand_dims(img, axis=0) # Add batch dim

    # Process state: normalize with dataset stats
    state_arr = np.array(state, dtype=np.float32)
    if stats is not None and "observation.state" in stats:
        s_mean = np.array(stats["observation.state"]["mean"], dtype=np.float32)
        s_std = np.array(stats["observation.state"]["std"], dtype=np.float32)
        s_std = np.clip(s_std, 1e-6, None)
        state_arr = (state_arr - s_mean) / s_std
        
    batch_inputs["state"] = np.expand_dims(state_arr, axis=0)
    return batch_inputs


def denormalize_action(action, stats):
    """Convert normalized action back to joint angles."""
    if stats is not None and "action" in stats:
        a_mean = np.array(stats["action"]["mean"], dtype=np.float32)
        a_std = np.array(stats["action"]["std"], dtype=np.float32)
        a_std = np.clip(a_std, 1e-6, None)
        action = action * a_std + a_mean
    return action


def load_stats(model_dir):
    """Load dataset stats."""
    cache_paths = [
        Path(model_dir) / "../../meta/stats.json", # Usually in results/run/checkpoints/pretrained
        Path(model_dir) / "stats.json",
        Path.home() / ".cache/huggingface/lerobot/JIMMAO/my_first_dataset/meta/stats.json",
        Path("my_first_dataset/meta/stats.json"),
        Path("stats.json"),
    ]
    for p in cache_paths:
        if p.exists():
            with open(p) as f:
                stats = json.load(f)
            print(f"   📊 Loaded stats from {p}")
            return stats
    print("   ⚠️ No stats.json found, actions will NOT be denormalized")
    return None


def main():
    parser = argparse.ArgumentParser(description="Deploy ONNX ACT policy")
    parser.add_argument("--onnx", type=str, required=True,
                        help="Path to .onnx model")
    parser.add_argument("--stats", type=str, default=".",
                        help="Path to pretrained model dir to find stats.json")
    parser.add_argument("--episode", type=str, required=True,
                        help="Path to recorded episode folder")
    parser.add_argument("--output", type=str, default="predicted_actions.npy",
                        help="Output file for 'save' mode")
    parser.add_argument("--device", type=str, default="cuda",
                        help="Device: cuda or cpu")
    args = parser.parse_args()

    stats = load_stats(args.stats)
    session = load_onnx_model(args.onnx, args.device)
    
    states, actions, caps, cam_names = load_episode(args.episode)
    total = len(states)
    predicted_actions = []

    print(f"\n🚀 Running ONNX inference on {total} frames...")

    for i in range(total):
        frames = read_frame(caps, cam_names, i)
        
        # 1. Prepare Inputs
        t_prep_start = time.time()
        inputs = prepare_observation_onnx(frames, states[i], stats)
        t_prep = time.time() - t_prep_start
        
        # 2. ONNX Inference
        t_infer_start = time.time()
        output_names = [session.get_outputs()[0].name]
        ort_outs = session.run(output_names, inputs)
        action_output = ort_outs[0] # Shape: (batch, chunk_size, action_dim)
        t_infer = time.time() - t_infer_start

        if i == 0:
            print(f"   [DEBUG] Output shape: {action_output.shape}")

        # 3. Post-processing
        # Take the first item in the batch, and the first action in the chunk for now.
        pred = action_output[0, 0] 
        pred = denormalize_action(pred, stats)
        predicted_actions.append(pred)

        if (i + 1) % 50 == 0:
            print(f"   Frame {i+1}/{total} | Prep/Infer: {(t_prep+t_infer)*1000:.1f}ms")

    predicted_actions = np.array(predicted_actions)
    np.save(args.output, predicted_actions)
    print(f"\n✅ Saved {predicted_actions.shape} predicted actions to {args.output}")
    print(f"   Format: [L_j1, L_j2, L_j3, L_j4, L_j5, L_j6, L_grip, R_j1, R_j2, R_j3, R_j4, R_j5, R_j6, R_grip]")

    # Also save actual for comparison
    actual_path = str(args.output).replace(".npy", "_actual.npy")
    np.save(actual_path, actions)
    print(f"   Saved actual actions to {actual_path}")

    for cap in caps.values():
        cap.release()


if __name__ == "__main__":
    main()
