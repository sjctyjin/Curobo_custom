#!/usr/bin/env python3
"""
LeRobot ACT Policy ONNX Export Script
Uses CPU-based TorchScript tracing to avoid GPU architecture issues.
The exported ONNX model can still run on any GPU via ONNXRuntime.
"""

import torch
import numpy as np
from pathlib import Path
from lerobot.policies.act.modeling_act import ACTPolicy


def export_act_to_onnx(checkpoint_path, output_path="act_policy.onnx"):
    print(f"Loading model from: {checkpoint_path}")
    policy = ACTPolicy.from_pretrained(checkpoint_path)
    policy.eval()

    # ===== KEY FIX: Use CPU for tracing =====
    # RTX 5090 (Blackwell) has CUBLAS issues during TorchScript tracing.
    # ONNX export only needs to trace the computation graph, not actually
    # run inference. CPU tracing produces the exact same ONNX file.
    device = "cpu"
    policy.to(device)
    print(f"  Using device: {device} (CPU tracing avoids GPU architecture issues)")

    # Dummy inputs matching the training dataset structure
    dummy_chest = torch.randn(1, 3, 480, 640, device=device)
    dummy_left  = torch.randn(1, 3, 480, 640, device=device)
    dummy_right = torch.randn(1, 3, 480, 640, device=device)
    dummy_state = torch.randn(1, 14, device=device)

    class ACTInferenceWrapper(torch.nn.Module):
        def __init__(self, policy):
            super().__init__()
            self.policy = policy

        def forward(self, cam_chest, cam_left, cam_right, state):
            observation = {
                'observation.images.chest': cam_chest,
                'observation.images.left_wrist': cam_left,
                'observation.images.right_wrist': cam_right,
                'observation.state': state,
            }
            with torch.no_grad():
                # [FIX] Use predict_action_chunk instead of select_action.
                # select_action contains a stateful queue that breaks during ONNX tracing.
                actions = self.policy.predict_action_chunk(observation)
            return actions

    wrapper = ACTInferenceWrapper(policy).eval().to(device)

    input_tuple = (dummy_chest, dummy_left, dummy_right, dummy_state)

    print(f"Exporting to {output_path} ...")
    print("  Using legacy TorchScript tracer (dynamo=False) on CPU")

    torch.onnx.export(
        wrapper,
        input_tuple,
        output_path,
        export_params=True,
        opset_version=14,
        do_constant_folding=True,
        input_names=['cam_chest', 'cam_left', 'cam_right', 'state'],
        output_names=['actions'],
        dynamo=False,
    )

    print(f"✅ ONNX Model successfully saved to: {output_path}")

    # Quick verification
    try:
        import onnx
        model = onnx.load(output_path)
        onnx.checker.check_model(model)
        print("✅ ONNX model verification passed")
        print(f"   Inputs:  {[inp.name for inp in model.graph.input]}")
        print(f"   Outputs: {[out.name for out in model.graph.output]}")
        # Show file size
        size_mb = Path(output_path).stat().st_size / (1024 * 1024)
        print(f"   Size:    {size_mb:.1f} MB")
    except ImportError:
        print("⚠️ onnx package not installed, skipping verification")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=str, required=True)
    parser.add_argument("--output", type=str, default="act_policy.onnx")
    args = parser.parse_args()
    export_act_to_onnx(args.checkpoint, args.output)
