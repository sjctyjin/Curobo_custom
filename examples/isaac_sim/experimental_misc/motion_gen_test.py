#!/usr/bin/env python3
"""
基於CuRobo官方IK的工作空間檢索表構建器（改良版）
- 等待你手動把 /World/target 拉到位後才開始
- 支援以 target 為中心的 3D 盒、或在 target 高度的一層薄平面
- 改善張量建立效能，關閉 CUDA Graph 以避坑
"""

try:
    import isaacsim
except ImportError:
    pass

import torch
import time
import pickle
import json
import numpy as np
from datetime import datetime
from scipy.spatial.transform import Rotation as R
import argparse

# 檢查CUDA（若沒有GPU會在這行報錯，請確認環境）
_ = torch.zeros(4, device="cuda:0")

parser = argparse.ArgumentParser()
parser.add_argument("--headless_mode", type=str, default=None)
parser.add_argument("--visualize_spheres", action="store_true", default=False)
parser.add_argument("--robot", type=str, default="franka.yml", help="robot configuration")

# 網格解析度
parser.add_argument("--grid_x", type=int, default=15, help="X方向網格數")
parser.add_argument("--grid_y", type=int, default=15, help="Y方向網格數")
parser.add_argument("--grid_z", type=int, default=8,  help="Z方向網格數")

# 全域盒（legacy/global_box 模式用）
parser.add_argument("--max_x", type=float, default=0.8, help="X方向最大範圍")
parser.add_argument("--max_y", type=float, default=0.8, help="Y方向最大範圍")
parser.add_argument("--max_z", type=float, default=0.8, help="Z方向最大範圍")
parser.add_argument("--min_z", type=float, default=0.1, help="Z方向最小範圍（global_box 模式）")

# 新增：以 target 為中心的模式
parser.add_argument("--wait_to_start", action="store_true",
                    help="載入場景後先等待，讓你把 /World/target 拉到指定位置，按 Enter 才開始")
parser.add_argument("--grid_mode", type=str, default="box_around_target",
                    choices=["box_around_target", "plane_at_target_z", "global_box"],
                    help="網格生成模式")
parser.add_argument("--box_size", type=float, nargs=3, default=[0.6, 0.6, 0.4],
                    help="box_around_target 模式：盒子尺寸 [dx dy dz] (m)")
parser.add_argument("--plane_size", type=float, nargs=2, default=[0.6, 0.6],
                    help="plane_at_target_z 模式：平面大小 [dx dy] (m)")
parser.add_argument("--plane_thickness", type=float, default=0.02,
                    help="plane_at_target_z 模式：厚度 dz (m)")

# 姿態與輸出
parser.add_argument("--orientation_samples", type=int, default=12, help="每個位置測試的姿態數量")
parser.add_argument("--output_file", type=str, default="workspace_lookup_table.pkl", help="輸出檢索表文件")

args = parser.parse_args()

from omni.isaac.kit import SimulationApp
simulation_app = SimulationApp({
    "headless": args.headless_mode is not None,
    "width": "1920",
    "height": "1080",
})

import carb
from helper import add_extensions, add_robot_to_scene
from omni.isaac.core import World
from omni.isaac.core.objects import cuboid, sphere
from omni.isaac.core.utils.prims import get_prim_at_path
from pxr import UsdGeom, Usd 

# CuRobo imports
from curobo.geom.sdf.world import CollisionCheckerType
from curobo.geom.types import WorldConfig
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from curobo.types.state import JointState
from curobo.util.logger import setup_curobo_logger
from curobo.util.usd_helper import UsdHelper
from curobo.util_file import (get_robot_configs_path, get_world_configs_path,
                             join_path, load_yaml)
from curobo.wrap.reacher.ik_solver import IKSolver, IKSolverConfig


def get_pose_grid(n_x, n_y, n_z, max_x, max_y, max_z, min_z=0.1):
    """legacy: 以原點為中心的全域盒"""
    x = np.linspace(-max_x, max_x, n_x)
    y = np.linspace(-max_y, max_y, n_y)
    z = np.linspace(min_z,  max_z, n_z)
    x, y, z = np.meshgrid(x, y, z, indexing="ij")
    out = np.zeros((n_x * n_y * n_z, 3))
    out[:, 0] = x.flatten()
    out[:, 1] = y.flatten()
    out[:, 2] = z.flatten()
    return out


def get_pose_grid_center_size(center, size, n_x, n_y, n_z):
    """以中心+尺寸生成 3D 網格（立方盒）"""
    cx, cy, cz = center
    dx, dy, dz = size
    x = np.linspace(cx - dx/2, cx + dx/2, n_x)
    y = np.linspace(cy - dy/2, cy + dy/2, n_y)
    z = np.linspace(cz - dz/2, cz + dz/2, n_z)
    x, y, z = np.meshgrid(x, y, z, indexing="ij")
    out = np.zeros((n_x * n_y * n_z, 3))
    out[:, 0] = x.flatten()
    out[:, 1] = y.flatten()
    out[:, 2] = z.flatten()
    return out


def generate_test_orientations(num_samples=12):
    """生成多樣化的測試姿態（四元數 wxyz）"""
    orientations = []

    # 1) 常用抓取姿態（靠近向下）
    basic_eulers = [
        [0, -np.pi/2, 0],        # 垂直向下
        [0, -np.pi/4, 0],        # 45 度向下
        [0, -3*np.pi/4, 0],      # 135 度向下
        [0, 0, 0],               # 水平
        [np.pi/2, -np.pi/2, 0],  # 側向
        [-np.pi/2, -np.pi/2, 0], # 另一側向
    ]
    for e in basic_eulers:
        q_xyzw = R.from_euler('xyz', e).as_quat()
        orientations.append([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])  # wxyz

    # 2) 圍繞 Z 軸旋轉（保持向下）
    for ang in np.linspace(0, 2*np.pi, 6, endpoint=False):
        q_xyzw = R.from_euler('xyz', [0, -np.pi/2, ang]).as_quat()
        orientations.append([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])

    # 3) 若需要補足，加入隨機（以向下為主）
    rng = np.random.default_rng(1234)
    while len(orientations) < num_samples:
        roll  = rng.uniform(-np.pi/2, np.pi/2)
        pitch = rng.uniform(-5*np.pi/6, -np.pi/6)  # 大多向下
        yaw   = rng.uniform(-np.pi, np.pi)
        q_xyzw = R.from_euler('xyz', [roll, pitch, yaw]).as_quat()
        orientations.append([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])

    return orientations[:num_samples]


def draw_reachability_points(positions, orientations_per_pos, tensor_args):
    """繪製可達性點，顏色表示可達姿態數量"""
    try:
        from omni.isaac.debug_draw import _debug_draw
    except ImportError:
        from isaacsim.util.debug_draw import _debug_draw

    draw = _debug_draw.acquire_debug_draw_interface()
    draw.clear_points()

    point_list, colors, sizes = [], [], []
    max_orientations = max(orientations_per_pos) if orientations_per_pos else 1

    for pos, num_o in zip(positions, orientations_per_pos):
        point_list.append(tuple(pos))
        if num_o == 0:
            colors.append((1.0, 0.0, 0.0, 0.3))          # 紅：不可達
            sizes.append(20.0)
        else:
            intensity = num_o / max_orientations
            colors.append((0.0, intensity, 1.0 - intensity, 0.7))  # 綠→藍
            sizes.append(30.0 + 20.0 * intensity)

    draw.draw_points(point_list, colors, sizes)


class WorkspaceAnalyzer:
    """工作空間分析器"""

    def __init__(self, ik_solver, tensor_args):
        self.ik_solver = ik_solver
        self.tensor_args = tensor_args
        self.workspace_data = {
            'position_orientation_map': {},
            'reachable_positions': [],
            'analysis_params': {},
            'timestamp': datetime.now().isoformat()
        }

    def analyze_workspace(self, positions, test_orientations, batch_size=500):
        """分析整個工作空間"""
        print("開始工作空間分析...")
        print(f"總位置數: {len(positions)}")
        print(f"每位置測試姿態數: {len(test_orientations)}")
        print(f"總測試次數: {len(positions) * len(test_orientations)}")

        total_positions = len(positions)
        start_time = time.time()
        orientations_per_position = []

        # 轉換姿態為張量（float32 / GPU）
        test_orientations_tensor = torch.as_tensor(
            test_orientations, dtype=torch.float32, device=self.tensor_args.device
        )

        # 分批處理位置以避免GPU記憶體不足
        for batch_start in range(0, total_positions, batch_size):
            batch_end = min(batch_start + batch_size, total_positions)
            batch_positions = positions[batch_start:batch_end]

            print(f"處理批次 {batch_start//batch_size + 1}/{(total_positions-1)//batch_size + 1}: "
                  f"位置 {batch_start}-{batch_end}")

            # 為每個位置測試所有姿態
            for pos_idx, position in enumerate(batch_positions):
                global_pos_idx = batch_start + pos_idx

                if global_pos_idx % 200 == 0:
                    elapsed = time.time() - start_time
                    progress = global_pos_idx / max(1, total_positions) * 100.0
                    avg_time = elapsed / max(1, (global_pos_idx + 1))
                    eta = avg_time * (total_positions - global_pos_idx)
                    print(f"  進度: {progress:.1f}%, 平均時間: {avg_time*1000:.1f}ms/位置, ETA: {eta:.0f}s")

                # 建立 (N,3) 位置批
                num_orientations = len(test_orientations)
                pos_t = torch.as_tensor(position, dtype=torch.float32, device=self.tensor_args.device)
                batch_positions_repeated = pos_t.unsqueeze(0).repeat(num_orientations, 1)

                # 組 Pose 批次
                pose_batch = Pose(
                    position=batch_positions_repeated,
                    quaternion=test_orientations_tensor
                )

                # 執行批次IK求解
                try:
                    with torch.no_grad():
                        result = self.ik_solver.solve_batch(pose_batch)

                    success_mask = result.success.detach().cpu().numpy()
                    successful_orientations = []
                    for i, is_success in enumerate(success_mask):
                        if is_success:
                            orientation_data = {
                                'quaternion': test_orientations[i],
                                'joint_solution': result.solution[i].detach().cpu().numpy().tolist()
                            }
                            successful_orientations.append(orientation_data)

                    pos_key = tuple(np.asarray(position, dtype=float))
                    if successful_orientations:
                        self.workspace_data['position_orientation_map'][pos_key] = successful_orientations
                        self.workspace_data['reachable_positions'].append(np.asarray(position).tolist())

                    orientations_per_position.append(len(successful_orientations))

                except Exception as e:
                    print(f"位置 {position} IK求解失敗: {e}")
                    orientations_per_position.append(0)

        total_time = time.time() - start_time

        # 統計結果
        total_reachable_positions = len(self.workspace_data['reachable_positions'])
        total_orientations = sum(len(orients) for orients in
                                 self.workspace_data['position_orientation_map'].values())

        print(f"\n=== 工作空間分析完成 ===")
        print(f"總用時: {total_time:.1f}秒")
        print(f"可達位置: {total_reachable_positions}/{total_positions} "
              f"({(total_reachable_positions/max(1,total_positions))*100:.1f}%)")
        print(f"總可達姿態: {total_orientations}")
        avg_per_pos = (total_orientations / max(1, total_reachable_positions))
        print(f"平均每可達位置姿態數: {avg_per_pos:.1f}")

        self.workspace_data['analysis_params'] = {
            'total_positions': total_positions,
            'total_reachable_positions': total_reachable_positions,
            'total_orientations': total_orientations,
            'orientations_per_position': len(test_orientations),
            'analysis_time': total_time
        }

        # 視覺化
        draw_reachability_points(positions, orientations_per_position, self.tensor_args)

        return orientations_per_position

    def save_workspace_data(self, filename):
        """保存工作空間數據為檢索表"""
        with open(filename, 'wb') as f:
            pickle.dump(self.workspace_data, f)

        summary_file = filename.replace('.pkl', '_summary.json')
        summary_data = {
            'reachable_positions': self.workspace_data['reachable_positions'],
            'analysis_params': self.workspace_data['analysis_params'],
            'timestamp': self.workspace_data['timestamp']
        }
        with open(summary_file, 'w') as f:
            json.dump(summary_data, f, indent=2, default=str)

        print(f"工作空間檢索表已保存:")
        print(f"  完整數據: {filename}")
        print(f"  摘要數據: {summary_file}")


def main():
    try:
        setup_curobo_logger("warn")
        add_extensions(simulation_app, args.headless_mode)

        # 建立世界
        my_world = World(stage_units_in_meters=1.0)
        stage = my_world.stage
        xform = stage.DefinePrim("/World", "Xform")
        stage.SetDefaultPrim(xform)
        stage.DefinePrim("/curobo", "Xform")

        # 添加目標立方體（可拖動）
        target = cuboid.VisualCuboid(
            "/World/target",
            position=np.array([0.6, 0, 0.9]),    # 初始高度改高一些（避免貼地直覺誤會）
            orientation=np.array([0.699, 0.071, 0.708, -0.070]),
            color=np.array([1.0, 0.0, 0.0]),
            size=0.05,
        )

        # 初始化USD與張量
        usd_help = UsdHelper()
        usd_help.load_stage(my_world.stage)
        tensor_args = TensorDeviceType()

        # 載入機器人
        robot_cfg = load_yaml(join_path(get_robot_configs_path(), args.robot))["robot_cfg"]
        j_names = robot_cfg["kinematics"]["cspace"]["joint_names"]
        default_config = robot_cfg["kinematics"]["cspace"]["retract_config"]

        world_cfg = WorldConfig(cuboid=[], mesh=[], sphere=[])
        usd_help.add_world_to_stage(world_cfg, base_frame="/World")
        my_world.scene.add_default_ground_plane()

        robot, robot_prim_path = add_robot_to_scene(robot_cfg, my_world)

        # 啟動物理
        my_world.reset()
        for _ in range(10):
            my_world.step(render=True)

        print("初始化機器人姿態...")
        if hasattr(robot, "_articulation_view"):
            robot._articulation_view.initialize()
        idx_list = [robot.get_dof_index(x) for x in j_names]
        robot.set_joint_positions(default_config, idx_list)
        if hasattr(robot._articulation_view, "set_max_efforts"):
            robot._articulation_view.set_max_efforts(
                values=np.array([5000] * len(idx_list)),
                joint_indices=idx_list
            )
        for _ in range(10):
            my_world.step(render=True)

        # IK 求解器（關閉 CUDA Graph）
        print("初始化IK求解器...")
        ik_config = IKSolverConfig.load_from_robot_config(
            robot_cfg, None,
            rotation_threshold=0.05,
            position_threshold=0.005,
            num_seeds=20,
            self_collision_check=True,
            tensor_args=tensor_args,
            use_cuda_graph=False,
        )
        ik_solver = IKSolver(ik_config)

        # ======= ★ 等你把 target 拉到位，再開始生成網格與分析 =========
        if args.wait_to_start:
            try:
                input("請在視窗中把 /World/target 拉到你要的中心位置，準備好後按 Enter 開始生網格與分析…")
            except EOFError:
                print("無法讀取 stdin，略過等待。")
        # 讀 target 世界座標
        try:
            t_pos, t_quat = target.get_world_pose()
        except Exception:
            prim = get_prim_at_path("/World/target")
            xformable = UsdGeom.Xformable(prim)
            M = xformable.ComputeLocalToWorldTransform(Usd.TimeCode.Default())  # 4x4
            M = np.array(M)  # 轉 numpy
            t_pos = M[:3, 3]
            # 由旋轉矩陣轉四元數（xyzw → wxyz）
            quat_xyzw = R.from_matrix(M[:3, :3]).as_quat()
            t_quat = np.array([quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]])
        t_pos = np.array(t_pos, dtype=float)

        # 生成位置網格（依模式）
        print("生成測試網格和姿態...")
        if args.grid_mode == "box_around_target":
            positions = get_pose_grid_center_size(
                center=t_pos.tolist(),
                size=args.box_size,
                n_x=args.grid_x, n_y=args.grid_y, n_z=args.grid_z
            )
        elif args.grid_mode == "plane_at_target_z":
            dx, dy = args.plane_size
            dz = args.plane_thickness
            positions = get_pose_grid_center_size(
                center=[t_pos[0], t_pos[1], t_pos[2]],
                size=[dx, dy, dz],
                n_x=args.grid_x, n_y=args.grid_y, n_z=args.grid_z
            )
        else:  # global_box
            positions = get_pose_grid(
                args.grid_x, args.grid_y, args.grid_z,
                args.max_x, args.max_y, args.max_z,
                min_z=args.min_z
            )

        # 印出網格範圍讓你確認（不會再貼地）
        print(f"網格 X 範圍: [{positions[:,0].min():.3f}, {positions[:,0].max():.3f}] m")
        print(f"網格 Y 範圍: [{positions[:,1].min():.3f}, {positions[:,1].max():.3f}] m")
        print(f"網格 Z 範圍: [{positions[:,2].min():.3f}, {positions[:,2].max():.3f}] m")

        # 生成測試姿態
        test_orientations = generate_test_orientations(args.orientation_samples)
        print(f"生成的測試姿態數量: {len(test_orientations)}")

        # 預熱 IK（batch 形狀與正式一致較穩）
        print("預熱IK求解器...")
        with torch.no_grad():
            warm_pos = torch.as_tensor([t_pos.tolist()] * len(test_orientations),
                                       dtype=torch.float32, device=tensor_args.device)
            # warm_quat = torch.as_tensor(test_orientations, dtype=torch.float32, device=tensor_args.device)
            warm_pos = torch.tensor([[0.6, 0.0, 1.0]], device=tensor_args.device, requires_grad=True)
            warm_quat = torch.tensor([test_orientations[0]], device=tensor_args.device, requires_grad=True)
            ik_solver.solve_batch(Pose(position=warm_pos, quaternion=warm_quat))
        print("IK求解器預熱完成")

        # 分析
        analyzer = WorkspaceAnalyzer(ik_solver, tensor_args)
        print("\n" + "="*60)
        print("開始工作空間分析 - 這可能需要幾分鐘時間")
        print("="*60)

        orientations_per_pos = analyzer.analyze_workspace(positions, test_orientations)

        # 保存結果
        analyzer.workspace_data['analysis_params'].update({
            'grid_mode': args.grid_mode,
            'box_size': args.box_size,
            'plane_size': args.plane_size,
            'plane_thickness': args.plane_thickness,
            'min_z': args.min_z,
            'target_center': t_pos.tolist(),
        })
        analyzer.save_workspace_data(args.output_file)

        print(f"\n完成！檢索表已保存為: {args.output_file}")
        print("\n使用方法:")
        print(f"lookup_table = PoseLookupTable('{args.output_file}')")

        # 保持可視化
        print("\n按 Ctrl+C 停止程序…")
        try:
            while simulation_app.is_running():
                my_world.step(render=True)
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("用戶中斷，正在退出...")

    except Exception as e:
        print(f"程序執行出錯: {e}")
        import traceback
        traceback.print_exc()
    finally:
        simulation_app.close()


if __name__ == "__main__":
    main()
