#!/usr/bin/env python3
"""
Isaac Sim Episode Replay from .npy + Synchronized Video
========================================================
Loads recorded actions.npy and replays the 14-DOF joint values on the dual
Piper arms in Isaac Sim, while also displaying the 3 camera videos
(chest / left_wrist / right_wrist) in a synchronized OpenCV window.

Usage:
    python replay_in_sim.py --npy ../../recorded_data/episode_0001/actions.npy
    python replay_in_sim.py --npy ../../recorded_data/episode_0001/actions.npy --fps 15
    python replay_in_sim.py --npy predicted_actions.npy --video_dir ../../recorded_data/episode_0001
"""

import argparse
import os
import sys
import time

# Must be before any Omniverse imports
try:
    from isaacsim import SimulationApp
except ImportError:
    from omni.isaac.kit import SimulationApp

parser = argparse.ArgumentParser(description="Replay .npy joint data in Isaac Sim + Video")
parser.add_argument("--npy", type=str, required=True, help="Path to .npy file (T, 14)")
parser.add_argument("--video_dir", type=str, default=None,
                    help="Path to episode folder with videos. If not set, uses same folder as .npy")
parser.add_argument("--robot", type=str, default="dual_piper_car_up.yml", help="Robot config YAML")
parser.add_argument("--fps", type=int, default=30, help="Playback FPS")
parser.add_argument("--loop", action="store_true", help="Loop playback")
parser.add_argument("--smooth", type=float, default=0.3,
                    help="EMA smoothing alpha (0.0=max smooth, 1.0=no smooth, default=0.3)")
parser.add_argument("--external_robot_configs_path", type=str, default=None)
parser.add_argument("--headless_mode", type=str, default=None)
args = parser.parse_args()

simulation_app = SimulationApp({"headless": args.headless_mode is not None,
                                "width": "1920", "height": "1080"})

import copy
import cv2
import numpy as np
from omni.isaac.core import World
from curobo.util_file import get_robot_configs_path, load_yaml
from curobo.types.base import TensorDeviceType


def open_videos(video_dir):
    """Open 3 camera video files, trying different naming conventions."""
    cam_names = ["chest", "left_wrist", "right_wrist"]
    # Try different naming: cam_chest.mp4, chest.mp4
    name_patterns = [
        lambda n: f"cam_{n}.mp4",
        lambda n: f"{n}.mp4",
    ]
    caps = {}
    for name in cam_names:
        for pattern in name_patterns:
            path = os.path.join(video_dir, pattern(name))
            if os.path.exists(path):
                caps[name] = cv2.VideoCapture(path)
                print(f"   ✅ Opened video: {os.path.basename(path)}")
                break
        if name not in caps:
            print(f"   ⚠️ No video for {name}")
    return caps, cam_names


def read_video_frame(caps, cam_names, frame_idx):
    """Read and combine 3 camera frames into a single display."""
    frames = []
    for name in cam_names:
        if name in caps:
            caps[name].set(cv2.CAP_PROP_POS_FRAMES, frame_idx)
            ret, frame = caps[name].read()
            if ret:
                cv2.putText(frame, name, (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
                frames.append(frame)
            else:
                frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
        else:
            frames.append(np.zeros((480, 640, 3), dtype=np.uint8))
    return np.hstack(frames)


def main():
    # ── Load .npy data ──
    actions = np.load(args.npy)
    print(f"✅ Loaded {args.npy}: shape={actions.shape}")
    if actions.ndim != 2 or actions.shape[1] != 14:
        print(f"❌ Expected shape (T, 14), got {actions.shape}")
        return

    total_frames = len(actions)
    MAX_DRIVE_TARGET = 2.0 * np.pi

    # ── Open Videos ──
    video_dir = args.video_dir or os.path.dirname(os.path.abspath(args.npy))
    print(f"\n📹 Looking for videos in: {video_dir}")
    caps, cam_names = open_videos(video_dir)
    has_video = len(caps) > 0

    if has_video:
        cv2.namedWindow("Episode Replay", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("Episode Replay", 1600, 500)

    # ── World Setup ──
    my_world = World(stage_units_in_meters=1.0)
    my_world.scene.add_default_ground_plane()
    tensor_args = TensorDeviceType()

    def safe_join(p1, p2):
        if isinstance(p2, dict): raise ValueError("Bad path")
        return os.path.normpath(os.path.join(p1, p2))

    # ── Load Robot ──
    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    cfg_raw = load_yaml(safe_join(robot_cfg_path, args.robot))
    robot_cfg = cfg_raw.get("robot_cfg", cfg_raw)

    arm1_joints = [f'arm1_joint{i}' for i in range(1, 8)]
    arm2_joints = [f'arm2_joint{i}' for i in range(1, 8)]
    wheel_joints = ['front_right_wheel', 'front_left_wheel',
                    'rear_left_wheel', 'rear_right_wheel']
    full_joints = arm1_joints + arm2_joints + wheel_joints

    robot_cfg_scene = copy.deepcopy(robot_cfg)
    if "lock_joints" in robot_cfg_scene.get("kinematics", {}):
        robot_cfg_scene["kinematics"]["lock_joints"] = {}
    robot_cfg_scene["kinematics"]["cspace"]["joint_names"] = full_joints
    n_joints = len(full_joints)
    robot_cfg_scene["kinematics"]["cspace"]["retract_config"] = [0.0] * n_joints
    robot_cfg_scene["kinematics"]["cspace"]["null_space_weight"] = [1.0] * n_joints
    robot_cfg_scene["kinematics"]["cspace"]["cspace_distance_weight"] = [1.0] * n_joints

    from helper import add_robot_to_scene, add_extensions
    add_extensions(simulation_app, args.headless_mode)
    robot, robot_prim_path = add_robot_to_scene(robot_cfg_scene, my_world)
    print(f"✅ Robot loaded: {robot_prim_path}")

    wheel_home = [0.0, 0.0, 0.0, 0.0]

    # ── Playback ──
    print(f"\n🎬 Replaying {total_frames} frames at {args.fps} FPS")
    print(f"   ⏱ Duration: {total_frames / args.fps:.1f} seconds")
    if has_video:
        print(f"   📹 Video: {len(caps)} camera(s) synced")
    print(f"   🔁 Loop: {args.loop}")
    print(f"   Controls: [SPACE] pause  [A/D] step  [Q] quit\n")

    my_world.play()
    step = 0
    frame_idx = 0
    paused = False
    last_frame_time = time.time()
    smoothed_q = None  # EMA smoothing state
    alpha = max(0.0, min(1.0, args.smooth))
    if alpha < 1.0:
        print(f"   🔄 Smoothing: EMA alpha={alpha} (lower=smoother)")

    while simulation_app.is_running():
        my_world.step(render=True)
        if not my_world.is_playing():
            continue

        step += 1

        # Initialize robot
        if step < 30:
            if step == 1:
                robot._articulation_view.initialize()
            act = actions[0]
            full_q = np.concatenate([
                act[:6], [act[6]], act[7:13], [act[13]], wheel_home
            ])
            full_q = np.clip(full_q, -MAX_DRIVE_TARGET, MAX_DRIVE_TARGET)
            idx = [robot.get_dof_index(n) for n in full_joints]
            robot.set_joint_positions(full_q, idx)
            continue

        # ── Show Video (sync with sim) ──
        if has_video:
            display = read_video_frame(caps, cam_names, frame_idx)
            act = actions[frame_idx]

            # Draw joint info overlay
            y = display.shape[0] - 120
            lh = 22
            cv2.putText(display, f"Frame: {frame_idx}/{total_frames-1}  FPS: {args.fps}",
                        (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            y += lh
            cv2.putText(display,
                        f"L: [{act[0]:.2f} {act[1]:.2f} {act[2]:.2f} {act[3]:.2f} {act[4]:.2f} {act[5]:.2f}] g={act[6]:.2f}",
                        (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
            y += lh
            cv2.putText(display,
                        f"R: [{act[7]:.2f} {act[8]:.2f} {act[9]:.2f} {act[10]:.2f} {act[11]:.2f} {act[12]:.2f}] g={act[13]:.2f}",
                        (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

            if paused:
                cv2.putText(display, "PAUSED", (display.shape[1]//2-60, 50),
                            cv2.FONT_HERSHEY_SIMPLEX, 1.5, (0, 0, 255), 3)

            cv2.imshow("Episode Replay", display)

            # Handle keyboard
            key = cv2.waitKey(1) & 0xFF
            if key == ord('q') or key == 27:
                break
            elif key == ord(' '):
                paused = not paused
            elif key == ord('a') and paused:
                frame_idx = max(0, frame_idx - 1)
            elif key == ord('d') and paused:
                frame_idx = min(total_frames - 1, frame_idx + 1)

        # ── Throttle to target FPS ──
        if not paused:
            now = time.time()
            if now - last_frame_time < 1.0 / args.fps:
                continue
            last_frame_time = now

        # ── Apply joints to sim (with optional EMA smoothing) ──
        act = actions[frame_idx]
        if smoothed_q is None:
            smoothed_q = act.copy()
        else:
            smoothed_q = alpha * act + (1.0 - alpha) * smoothed_q
        use_q = smoothed_q
        full_q_target = np.concatenate([
            use_q[:6], [use_q[6]], use_q[7:13], [use_q[13]], wheel_home
        ])
        full_q_target = np.clip(full_q_target, -MAX_DRIVE_TARGET, MAX_DRIVE_TARGET)
        idx = np.array([robot.get_dof_index(n) for n in full_joints], dtype=int)
        robot.set_joint_positions(full_q_target, idx)

        # Print progress
        if frame_idx % 60 == 0:
            print(f"  Frame {frame_idx:4d}/{total_frames-1} | "
                  f"L:[{act[0]:+.2f} {act[1]:+.2f} {act[2]:+.2f}] grip={act[6]:.2f} | "
                  f"R:[{act[7]:+.2f} {act[8]:+.2f} {act[9]:+.2f}] grip={act[13]:.2f}")

        # Advance frame (only if not paused)
        if not paused:
            frame_idx += 1
            if frame_idx >= total_frames:
                if args.loop:
                    frame_idx = 0
                    smoothed_q = None  # Reset smoothing on loop
                    print(f"\n🔁 Looping...")
                else:
                    print(f"\n✅ Replay finished ({total_frames} frames)")
                    while simulation_app.is_running():
                        my_world.step(render=True)
                        if has_video:
                            if cv2.waitKey(30) & 0xFF in [ord('q'), 27]:
                                break
                    break

    # Cleanup
    for cap in caps.values():
        cap.release()
    if has_video:
        cv2.destroyAllWindows()
    simulation_app.close()


if __name__ == "__main__":
    main()
