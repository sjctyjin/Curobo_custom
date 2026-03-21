"""
convert_to_lerobot.py
=====================
Converts our custom numpy/mp4 episode folders into the exact directory
structure expected by LeRobot v3.0 (HuggingFace Datasets + Parquet).

LeRobot v3.0 expects:
  my_dataset/
    meta/
      info.json
      tasks.parquet                             # Single file
      episodes/
        chunk-000/
          file-000.parquet                      # Episode metadata
    data/
      chunk-000/
        file-000.parquet                        # Frame-level data (actions, states, indices)
    videos/
      observation.images.chest/
        chunk-000/
          file-000.mp4
      observation.images.left_wrist/
        chunk-000/
          file-000.mp4
      ...

Usage:
  python convert_to_lerobot.py --source my_raw_data --output my_lerobot_dataset
  python convert_to_lerobot.py --source my_raw_data --output my_lerobot_dataset --task "pick up red block"
"""

import json
import argparse
import numpy as np
import shutil
from pathlib import Path

def convert_to_lerobot(source_dir, output_dir, task_description="pickup object"):
    source_dir = Path(source_dir)
    output_dir = Path(output_dir)

    if not source_dir.exists():
        print(f"❌ Source {source_dir} not found.")
        return

    # Find all episode folders (Skip failed ones!)
    episodes = sorted([
        d for d in source_dir.iterdir() 
        if d.is_dir() and d.name.startswith("episode_") and not d.name.endswith("_fail")
    ])
    if not episodes:
        print(f"❌ No episode folders found in {source_dir}.")
        return

    print(f"Found {len(episodes)} episodes. Converting to LeRobot v3.0 format...")

    try:
        import pandas as pd
    except ImportError:
        print("❌ Please run: pip install pandas pyarrow")
        return

    # =========================================================================
    # 1. Create directory structure
    # =========================================================================
    if output_dir.exists():
        shutil.rmtree(output_dir)
    
    meta_dir = output_dir / "meta"
    episodes_pq_dir = meta_dir / "episodes" / "chunk-000"
    data_pq_dir = output_dir / "data" / "chunk-000"
    videos_dir = output_dir / "videos"
    
    episodes_pq_dir.mkdir(parents=True)
    data_pq_dir.mkdir(parents=True)
    videos_dir.mkdir(parents=True)

    # =========================================================================
    # 2. Extract schema from first episode
    # =========================================================================
    first_meta = json.loads((episodes[0] / "metadata.json").read_text())
    fps = first_meta.get("fps", 30)
    cameras = first_meta.get("cameras", [])
    action_dim = first_meta.get("action_dim", 14)
    state_dim = first_meta.get("state_dim", 14)

    # =========================================================================
    # 3. Process each episode
    # =========================================================================
    all_frame_rows = []
    episode_metadata_rows = []
    global_idx = 0

    for ep_idx, ep_dir in enumerate(episodes):
        print(f"  📦 Processing {ep_dir.name} (episode {ep_idx})...")
        meta = json.loads((ep_dir / "metadata.json").read_text())
        n_frames = meta["num_frames"]

        actions = np.load(ep_dir / "actions.npy")
        states = np.load(ep_dir / "states.npy")

        # Build per-frame rows
        for frame_i in range(n_frames):
            row = {
                "timestamp": float(frame_i) / fps,
                "frame_index": frame_i,
                "episode_index": ep_idx,
                "index": global_idx,
                "task_index": 0,
            }
            # Pack action and state as lists (Arrow will serialize them)
            row["action"] = actions[frame_i].tolist()
            row["observation.state"] = states[frame_i].tolist()
            all_frame_rows.append(row)
            global_idx += 1

        # Copy video files with LeRobot naming convention
        for cam in cameras:
            src_vid = ep_dir / f"cam_{cam}.mp4"
            if src_vid.exists():
                # LeRobot v3 video key format: observation.images.<cam>
                vid_key = f"observation.images.{cam}"
                dst_dir = videos_dir / vid_key / "chunk-000"
                dst_dir.mkdir(parents=True, exist_ok=True)
                dst_vid = dst_dir / f"file-{ep_idx:03d}.mp4"
                shutil.copy2(src_vid, dst_vid)

        # Episode metadata row - LeRobot v3.0 requires ALL these columns
        ep_meta = {
            "episode_index": ep_idx,
            "tasks": json.dumps([task_description]),
            "length": n_frames,
            "task_index": 0,
            # Data file references
            "data/chunk_index": 0,
            "data/file_index": 0,
            # Dataset global frame range
            "dataset_from_index": global_idx - n_frames,
            "dataset_to_index": global_idx,
            # Meta episodes file references
            "meta/episodes/chunk_index": 0,
            "meta/episodes/file_index": 0,
        }
        # Video file references for EACH camera
        for cam in cameras:
            vid_key = f"observation.images.{cam}"
            ep_meta[f"videos/{vid_key}/chunk_index"] = 0
            ep_meta[f"videos/{vid_key}/file_index"] = ep_idx
            ep_meta[f"videos/{vid_key}/from_timestamp"] = 0.0
            ep_meta[f"videos/{vid_key}/to_timestamp"] = float(n_frames - 1) / fps
        
        episode_metadata_rows.append(ep_meta)

    # =========================================================================
    # 4. Write tasks.parquet (single file at meta/tasks.parquet)
    # =========================================================================
    df_tasks = pd.DataFrame([{"task_index": 0, "task": task_description}])
    tasks_path = meta_dir / "tasks.parquet"
    df_tasks.to_parquet(tasks_path, index=False)
    print(f"  ✅ tasks.parquet ({len(df_tasks)} tasks)")

    # =========================================================================
    # 5. Write episodes parquet (meta/episodes/chunk-000/file-000.parquet)
    # =========================================================================
    df_episodes = pd.DataFrame(episode_metadata_rows)
    df_episodes.to_parquet(episodes_pq_dir / "file-000.parquet", index=False)
    print(f"  ✅ episodes parquet ({len(df_episodes)} episodes)")

    # =========================================================================
    # 6. Write data parquet (data/chunk-000/file-000.parquet)
    # =========================================================================
    df_data = pd.DataFrame(all_frame_rows)
    df_data.to_parquet(data_pq_dir / "file-000.parquet", index=False)
    print(f"  ✅ data parquet ({len(df_data)} frames)")

    # =========================================================================
    # 7. Write meta/info.json
    # =========================================================================
    features = {
        "timestamp": {"dtype": "float32", "shape": [1], "names": None},
        "frame_index": {"dtype": "int64", "shape": [1], "names": None},
        "episode_index": {"dtype": "int64", "shape": [1], "names": None},
        "index": {"dtype": "int64", "shape": [1], "names": None},
        "task_index": {"dtype": "int64", "shape": [1], "names": None},
        "action": {
            "dtype": "float32",
            "shape": [action_dim],
            "names": [f"motor_{i}" for i in range(action_dim)]
        },
        "observation.state": {
            "dtype": "float32",
            "shape": [state_dim],
            "names": [f"motor_{i}" for i in range(state_dim)]
        },
    }

    for cam in cameras:
        vid_key = f"observation.images.{cam}"
        features[vid_key] = {
            "dtype": "video",
            "shape": [3, 480, 640],
            "names": ["channels", "height", "width"],
            "video_info": {
                "video.fps": fps,
                "video.codec": "mp4v",
                "video.pix_fmt": "yuv420p",
                "video.is_depth_map": False,
                "has_audio": False,
            },
        }

    info = {
        "codebase_version": "v3.0",
        "robot_type": "dual_piper",
        "total_episodes": len(episodes),
        "total_frames": global_idx,
        "total_tasks": 1,
        "total_videos": len(episodes) * len(cameras),
        "total_chunks": 1,
        "chunks_size": 1000,
        "data_files_size_in_mb": 100,
        "video_files_size_in_mb": 200,
        "fps": fps,
        "video": 1,
        "features": features,
        "splits": {"train": f"0:{len(episodes)}"},
        "data_path": "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
        "video_path": "videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4",
        "episodes_path": "meta/episodes/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
        "tasks_path": "meta/tasks.parquet",
    }

    with open(meta_dir / "info.json", "w") as f:
        json.dump(info, f, indent=2)
    print(f"  ✅ info.json")

    # =========================================================================
    # 8. Compute and write meta/stats.json
    # =========================================================================
    print("  📊 Computing dataset statistics...")
    
    # Collect all actions and states across all episodes
    all_actions = []
    all_states = []
    for ep_dir in episodes:
        all_actions.append(np.load(ep_dir / "actions.npy"))
        all_states.append(np.load(ep_dir / "states.npy"))
    
    all_actions = np.concatenate(all_actions, axis=0)  # (N, action_dim)
    all_states = np.concatenate(all_states, axis=0)    # (N, state_dim)
    
    def compute_feature_stats(data):
        """Compute mean, std, min, max, count for a feature array."""
        return {
            "mean": data.mean(axis=0).tolist(),
            "std": data.std(axis=0).tolist(),
            "min": data.min(axis=0).tolist(),
            "max": data.max(axis=0).tolist(),
            "count": [int(data.shape[0])],
            "q01": np.quantile(data, 0.01, axis=0).tolist(),
            "q10": np.quantile(data, 0.10, axis=0).tolist(),
            "q50": np.quantile(data, 0.50, axis=0).tolist(),
            "q90": np.quantile(data, 0.90, axis=0).tolist(),
            "q99": np.quantile(data, 0.99, axis=0).tolist(),
        }
    
    stats = {
        "action": compute_feature_stats(all_actions),
        "observation.state": compute_feature_stats(all_states),
    }
    
    with open(meta_dir / "stats.json", "w") as f:
        json.dump(stats, f, indent=2)
    print(f"  ✅ stats.json (action + state statistics)")

    # =========================================================================
    # Done!
    # =========================================================================
    print(f"\n🎉 Conversion Complete! Dataset saved to: {output_dir}")
    print(f"   Episodes: {len(episodes)}")
    print(f"   Total Frames: {global_idx}")
    print(f"   Cameras: {cameras}")
    print(f"\nLoad with:")
    print(f'  from lerobot.datasets import LeRobotDataset')
    print(f'  ds = LeRobotDataset("my/dataset", root="{output_dir}")')


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Convert raw episodes to LeRobot v3.0 format")
    parser.add_argument("--source", type=str, required=True, help="Directory containing extracted episode_XXXX folders")
    parser.add_argument("--output", type=str, default="lerobot_dataset", help="Output directory for LeRobot formatted dataset")
    parser.add_argument("--task", type=str, default="pickup object", help="Language instruction / task description for this dataset")
    args = parser.parse_args()

    convert_to_lerobot(args.source, args.output, args.task)
