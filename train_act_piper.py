"""
train_act_piper.py
==================
Train an ACT (Action Chunking with Transformers) policy on the Dual Piper
dataset using LeRobot v3 API.

Based on the official LeRobot ACT tutorial:
  examples/tutorial/act/act_training_example.py

Usage (run from the lerobot root directory):
  python train_act_piper.py --dataset ./my_first_dataset --steps 20000

Requirements:
  - LeRobot installed (pip install -e .)
  - my_first_dataset created by convert_to_lerobot.py
"""

import argparse
from pathlib import Path

import torch

from lerobot.configs.types import FeatureType
from lerobot.datasets.lerobot_dataset import LeRobotDataset, LeRobotDatasetMetadata
from lerobot.datasets.utils import dataset_to_policy_features
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACTPolicy
from lerobot.policies.factory import make_pre_post_processors


def make_delta_timestamps(delta_indices, fps):
    if delta_indices is None:
        return [0]
    return [i / fps for i in delta_indices]


def main():
    parser = argparse.ArgumentParser(description="Train ACT on Dual Piper Dataset")
    parser.add_argument("--dataset", type=str, default="./my_first_dataset",
                        help="Path to local LeRobot dataset folder")
    parser.add_argument("--steps", type=int, default=20000,
                        help="Number of training steps")
    parser.add_argument("--batch_size", type=int, default=8,
                        help="Batch size (8 for ~8GB GPU, 32 for 24GB+)")
    parser.add_argument("--lr", type=float, default=1e-4,
                        help="Learning rate")
    parser.add_argument("--save_freq", type=int, default=5000,
                        help="Save checkpoint every N steps")
    parser.add_argument("--output", type=str, default="outputs/act_piper",
                        help="Output directory for checkpoints")
    parser.add_argument("--device", type=str, default="cuda",
                        help="Device: cuda, cpu, or mps")
    args = parser.parse_args()

    output_dir = Path(args.output)
    output_dir.mkdir(parents=True, exist_ok=True)

    device = torch.device(args.device)
    print(f"🤖 Device: {device}")
    print(f"📂 Dataset: {args.dataset}")
    print(f"📦 Output: {output_dir}")

    # =========================================================================
    # 1. Load dataset metadata and extract features
    # =========================================================================
    print("\n📊 Loading dataset metadata...")
    dataset_metadata = LeRobotDatasetMetadata(args.dataset)
    features = dataset_to_policy_features(dataset_metadata.features)

    output_features = {key: ft for key, ft in features.items() if ft.type is FeatureType.ACTION}
    input_features = {key: ft for key, ft in features.items() if key not in output_features}

    print(f"  Input features: {list(input_features.keys())}")
    print(f"  Output features: {list(output_features.keys())}")

    # =========================================================================
    # 2. Create ACT Policy
    # =========================================================================
    print("\n🧠 Creating ACT Policy...")
    cfg = ACTConfig(
        input_features=input_features,
        output_features=output_features,
    )
    policy = ACTPolicy(cfg)
    preprocessor, postprocessor = make_pre_post_processors(
        cfg, dataset_stats=dataset_metadata.stats
    )

    policy.train()
    policy.to(device)

    total_params = sum(p.numel() for p in policy.parameters())
    trainable_params = sum(p.numel() for p in policy.parameters() if p.requires_grad)
    print(f"  Total params: {total_params:,}")
    print(f"  Trainable params: {trainable_params:,}")

    # =========================================================================
    # 3. Setup delta_timestamps for action chunking
    # =========================================================================
    delta_timestamps = {
        "action": make_delta_timestamps(cfg.action_delta_indices, dataset_metadata.fps),
    }
    # Add image features
    delta_timestamps |= {
        k: make_delta_timestamps(cfg.observation_delta_indices, dataset_metadata.fps)
        for k in cfg.image_features
    }
    print(f"\n⏱️ Delta timestamps: {list(delta_timestamps.keys())}")

    # =========================================================================
    # 4. Load dataset
    # =========================================================================
    print("\n📂 Loading dataset...")
    dataset = LeRobotDataset(args.dataset, delta_timestamps=delta_timestamps)
    print(f"  Total frames: {len(dataset)}")

    # =========================================================================
    # 5. Create optimizer and dataloader
    # =========================================================================
    optimizer = torch.optim.Adam(policy.parameters(), lr=args.lr)
    dataloader = torch.utils.data.DataLoader(
        dataset,
        batch_size=args.batch_size,
        shuffle=True,
        pin_memory=device.type != "cpu",
        drop_last=True,
        num_workers=4,
    )

    # =========================================================================
    # 6. Training loop
    # =========================================================================
    print(f"\n🚀 Starting training for {args.steps} steps...")
    print(f"   Batch size: {args.batch_size}")
    print(f"   Learning rate: {args.lr}")
    print(f"   Save every: {args.save_freq} steps\n")

    step = 0
    done = False
    best_loss = float("inf")

    while not done:
        for batch in dataloader:
            batch = preprocessor(batch)
            loss, _ = policy.forward(batch)
            loss.backward()
            optimizer.step()
            optimizer.zero_grad()

            current_loss = loss.item()

            if step % 10 == 0:
                print(f"  Step {step:6d}/{args.steps} | Loss: {current_loss:.4f}")

            if current_loss < best_loss:
                best_loss = current_loss

            # Save checkpoint
            if (step + 1) % args.save_freq == 0:
                ckpt_dir = output_dir / f"checkpoint_{step + 1}"
                ckpt_dir.mkdir(parents=True, exist_ok=True)
                policy.save_pretrained(ckpt_dir)
                preprocessor.save_pretrained(ckpt_dir)
                postprocessor.save_pretrained(ckpt_dir)
                print(f"  💾 Saved checkpoint to {ckpt_dir}")

            step += 1
            if step >= args.steps:
                done = True
                break

    # =========================================================================
    # 7. Save final model
    # =========================================================================
    final_dir = output_dir / "final"
    final_dir.mkdir(parents=True, exist_ok=True)
    policy.save_pretrained(final_dir)
    preprocessor.save_pretrained(final_dir)
    postprocessor.save_pretrained(final_dir)

    print(f"\n🎉 Training complete!")
    print(f"   Total steps: {step}")
    print(f"   Best loss: {best_loss:.4f}")
    print(f"   Final model: {final_dir}")
    print(f"\n   To deploy, load with:")
    print(f"     policy = ACTPolicy.from_pretrained('{final_dir}')")


if __name__ == "__main__":
    main()
