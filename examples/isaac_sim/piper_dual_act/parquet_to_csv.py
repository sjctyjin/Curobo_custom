#!/usr/bin/env python3
"""
Parquet 轉 CSV 工具
===================

使用方式:
    python parquet_to_csv.py episode_000000.parquet
    python parquet_to_csv.py episode_000000.parquet -o output.csv
    python parquet_to_csv.py /path/to/dataset --all
"""

import argparse
from pathlib import Path
import numpy as np
import pandas as pd


def parquet_to_csv(filepath: str, output: str = None):
    """將 parquet 轉換為 CSV"""
    
    df = pd.read_parquet(filepath)
    
    # 展開 state 和 action 陣列為個別欄位
    states = np.array(df['observation.state'].tolist())
    actions = np.array(df['action'].tolist())
    
    # 建立新的 DataFrame
    csv_data = {
        'timestamp': df['timestamp'],
        'frame_index': df['frame_index'],
        'episode_index': df['episode_index'],
        # State: J1-J6 + Gripper
        'state_j1': states[:, 0],
        'state_j2': states[:, 1],
        'state_j3': states[:, 2],
        'state_j4': states[:, 3],
        'state_j5': states[:, 4],
        'state_j6': states[:, 5],
        'state_gripper': states[:, 6],
        # Action: J1-J6 + Gripper
        'action_j1': actions[:, 0],
        'action_j2': actions[:, 1],
        'action_j3': actions[:, 2],
        'action_j4': actions[:, 3],
        'action_j5': actions[:, 4],
        'action_j6': actions[:, 5],
        'action_gripper': actions[:, 6],
        # Task
        'task_index': df['task_index'],
    }
    
    csv_df = pd.DataFrame(csv_data)
    
    # 輸出檔名
    if output is None:
        output = Path(filepath).stem + '.csv'
    
    csv_df.to_csv(output, index=False)
    print(f"✅ 已儲存: {output} ({len(csv_df)} rows)")
    
    return output


def convert_dataset(dataset_path: str):
    """轉換整個資料集"""
    
    dataset_path = Path(dataset_path)
    parquet_dir = dataset_path / "data" / "chunk-000"
    output_dir = dataset_path / "csv"
    output_dir.mkdir(exist_ok=True)
    
    parquet_files = sorted(parquet_dir.glob("episode_*.parquet"))
    
    print(f"📁 轉換 {len(parquet_files)} 個 episodes...")
    
    for pf in parquet_files:
        output = output_dir / (pf.stem + '.csv')
        parquet_to_csv(pf, output)
    
    print(f"\n✅ 完成！CSV 檔案在: {output_dir}")


def main():
    parser = argparse.ArgumentParser(description='Parquet 轉 CSV')
    parser.add_argument('path', help='Parquet 文件或資料集目錄')
    parser.add_argument('-o', '--output', help='輸出 CSV 檔名')
    parser.add_argument('--all', action='store_true', help='轉換整個資料集')
    
    args = parser.parse_args()
    path = Path(args.path)
    
    if args.all or path.is_dir():
        convert_dataset(path)
    else:
        parquet_to_csv(path, args.output)


if __name__ == "__main__":
    main()
