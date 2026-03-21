#!/usr/bin/env python3
"""
GR00T Parquet 資料檢視工具
==========================

使用方式:
    python parquet_viewer.py episode_000000.parquet
    python parquet_viewer.py episode_000000.parquet --plot
    python parquet_viewer.py /path/to/dataset --all
"""

import argparse
import sys
from pathlib import Path
import numpy as np
import pandas as pd

# 可選: 繪圖
try:
    import matplotlib.pyplot as plt

    HAS_PLOT = True
except ImportError:
    HAS_PLOT = False


def view_parquet(filepath: str, show_plot: bool = False):
    """查看單一 parquet 文件"""

    df = pd.read_parquet(filepath)
    states = np.array(df['observation.state'].tolist())
    actions = np.array(df['action'].tolist())

    print(f"""
{'=' * 60}
📊 Parquet: {Path(filepath).name}
{'=' * 60}

📋 基本資訊:
   幀數: {len(df)}
   時長: {df['timestamp'].max() - df['timestamp'].min():.1f} 秒
   FPS:  {len(df) / max(df['timestamp'].max() - df['timestamp'].min(), 0.1):.1f} Hz

🤖 State (observation.state):
   維度: {states.shape}
   範圍: [{states.min():.4f}, {states.max():.4f}]

🎯 Action:
   維度: {actions.shape}
   夾爪開啟: {np.sum(actions[:, 6] >= 0.5)} frames ({100 * np.sum(actions[:, 6] >= 0.5) / len(actions):.1f}%)
   夾爪關閉: {np.sum(actions[:, 6] < 0.5)} frames ({100 * np.sum(actions[:, 6] < 0.5) / len(actions):.1f}%)

📹 影片: {df['observation.images.ego_view'].iloc[0]['path']}
{'=' * 60}
""")

    # 顯示前幾筆
    print("🔍 前 3 筆 State:")
    for i in range(min(3, len(df))):
        print(f"   [{i}] {np.round(states[i], 4)}")

    print("\n🔍 後 3 筆 State:")
    for i in range(max(0, len(df) - 3), len(df)):
        print(f"   [{i}] {np.round(states[i], 4)}")

    # 繪圖
    if show_plot and HAS_PLOT:
        plot_episode(df, states, actions, filepath)


def plot_episode(df, states, actions, filepath):
    """繪製軌跡圖"""

    fig, axes = plt.subplots(3, 1, figsize=(12, 8))
    fig.suptitle(f'Episode: {Path(filepath).name}')

    timestamps = df['timestamp'].values
    joint_names = ['J1', 'J2', 'J3', 'J4', 'J5', 'J6']

    # 關節角度
    ax1 = axes[0]
    for i, name in enumerate(joint_names):
        ax1.plot(timestamps, states[:, i], label=name)
    ax1.set_ylabel('Joint Angle (rad)')
    ax1.legend(loc='upper right', ncol=6)
    ax1.grid(True, alpha=0.3)
    ax1.set_title('Joint Positions')

    # 夾爪狀態
    ax2 = axes[1]
    ax2.plot(timestamps, states[:, 6], 'b-', label='State')
    ax2.plot(timestamps, actions[:, 6], 'r--', label='Action', alpha=0.7)
    ax2.set_ylabel('Gripper')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    ax2.set_title('Gripper State vs Action')

    # Action 差異
    ax3 = axes[2]
    action_diff = np.linalg.norm(actions[:, :6] - states[:, :6], axis=1)
    ax3.plot(timestamps, action_diff, 'g-')
    ax3.set_xlabel('Time (s)')
    ax3.set_ylabel('Action-State Diff')
    ax3.grid(True, alpha=0.3)
    ax3.set_title('Action-State Difference (L2 norm)')

    plt.tight_layout()
    plt.savefig(f'{Path(filepath).stem}_plot.png', dpi=150)
    plt.show()
    print(f"\n📈 圖表已儲存: {Path(filepath).stem}_plot.png")


def view_dataset(dataset_path: str):
    """查看整個資料集"""

    dataset_path = Path(dataset_path)
    parquet_dir = dataset_path / "data" / "chunk-000"

    if not parquet_dir.exists():
        print(f"❌ 找不到: {parquet_dir}")
        return

    parquet_files = sorted(parquet_dir.glob("episode_*.parquet"))

    print(f"""
{'=' * 60}
📁 Dataset: {dataset_path.name}
{'=' * 60}
Episodes: {len(parquet_files)}
""")

    total_frames = 0
    total_duration = 0

    print(f"{'Episode':<20} {'Frames':>8} {'Duration':>10} {'FPS':>6}")
    print("-" * 50)

    for pf in parquet_files:
        df = pd.read_parquet(pf)
        frames = len(df)
        duration = df['timestamp'].max() - df['timestamp'].min()
        fps = frames / max(duration, 0.1)

        print(f"{pf.name:<20} {frames:>8} {duration:>9.1f}s {fps:>6.1f}")

        total_frames += frames
        total_duration += duration

    print("-" * 50)
    print(f"{'Total':<20} {total_frames:>8} {total_duration:>9.1f}s")
    print(
        f"\n平均每 episode: {total_frames / len(parquet_files):.0f} frames, {total_duration / len(parquet_files):.1f}s")


def main():
    parser = argparse.ArgumentParser(description='GR00T Parquet 檢視工具')
    parser.add_argument('path', help='Parquet 文件或資料集目錄')
    parser.add_argument('--plot', action='store_true', help='顯示軌跡圖')
    parser.add_argument('--all', action='store_true', help='查看整個資料集')

    args = parser.parse_args()
    path = Path(args.path)

    if args.all or path.is_dir():
        view_dataset(path)
    elif path.suffix == '.parquet':
        view_parquet(path, args.plot)
    else:
        print(f"❌ 不支援的格式: {path}")


if __name__ == "__main__":
    main()