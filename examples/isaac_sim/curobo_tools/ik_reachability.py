try:
    # Third Party
    import isaacsim
except ImportError:
    pass

# Third Party
import torch
import time
import numpy as np
from scipy.spatial.transform import Rotation as R

# Standard Library
import argparse

parser = argparse.ArgumentParser()
parser.add_argument(
    "--headless_mode",
    type=str,
    default=None,
    help="To run headless, use one of [native, websocket], webrtc might not work.",
)
parser.add_argument(
    "--visualize_spheres",
    action="store_true",
    help="When True, visualizes robot spheres",
    default=False,
)

parser.add_argument("--robot", type=str, default="franka.yml", help="robot configuration to load")
args = parser.parse_args()

############################################################

# Third Party
from omni.isaac.kit import SimulationApp

simulation_app = SimulationApp(
    {
        "headless": args.headless_mode is not None,
        "width": "1920",
        "height": "1080",
    }
)

# Standard Library
from typing import Dict

# Third Party
import carb
from helper import add_extensions, add_robot_to_scene
from omni.isaac.core import World
from omni.isaac.core.objects import cuboid, sphere

# CuRobo
from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel
from curobo.geom.sdf.world import CollisionCheckerType
from curobo.geom.types import WorldConfig
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from curobo.types.robot import JointState, RobotConfig
from curobo.util.logger import setup_curobo_logger
from curobo.util.usd_helper import UsdHelper
from curobo.util_file import (
    get_assets_path,
    get_filename,
    get_path_of_dir,
    get_robot_configs_path,
    get_world_configs_path,
    join_path,
    load_yaml,
)
from curobo.wrap.reacher.ik_solver import IKSolver, IKSolverConfig

# PhysX safety constant
MAX_DRIVE_TARGET = 2.0 * np.pi - 0.01

def get_pose_grid(n_x, n_y, n_z, max_x, max_y, max_z):
    x = np.linspace(-max_x, max_x, n_x)
    y = np.linspace(-max_y, max_y, n_y)
    z = np.linspace(0, max_z, n_z)
    x, y, z = np.meshgrid(x, y, z, indexing="ij")
    position_arr = np.zeros((n_x * n_y * n_z, 3))
    position_arr[:, 0] = x.flatten()
    position_arr[:, 1] = y.flatten()
    position_arr[:, 2] = z.flatten()
    return position_arr

def draw_points(pose, success):
    try:
        from omni.isaac.debug_draw import _debug_draw
    except ImportError:
        from isaacsim.util.debug_draw import _debug_draw
    draw = _debug_draw.acquire_debug_draw_interface()
    draw.clear_points()
    cpu_pos = pose.position.cpu().numpy()
    b, _ = cpu_pos.shape
    point_list = []
    colors = []
    for i in range(b):
        point_list += [(cpu_pos[i, 0], cpu_pos[i, 1], cpu_pos[i, 2])]
        if success[i].item():
            colors += [(0, 1, 0, 0.25)]
        else:
            colors += [(1, 0, 0, 0.25)]
    sizes = [40.0 for _ in range(b)]
    draw.draw_points(point_list, colors, sizes)

def main():
    try:
        setup_curobo_logger("warn")
        add_extensions(simulation_app, args.headless_mode)
        
        my_world = World(stage_units_in_meters=1.0)
        stage = my_world.stage
        xform = stage.DefinePrim("/World", "Xform")
        stage.SetDefaultPrim(xform)
        stage.DefinePrim("/curobo", "Xform")

        target = cuboid.VisualCuboid(
            "/World/target",
            position=np.array([0.5, 0, 0.5]),
            orientation=np.array([0, 1, 0, 0]),
            color=np.array([1.0, 0, 0]),
            size=0.05,
        )

        usd_help = UsdHelper()
        usd_help.load_stage(my_world.stage)
        tensor_args = TensorDeviceType()

        # Load Robot Config
        robot_full_cfg = load_yaml(join_path(get_robot_configs_path(), args.robot))
        robot_cfg = robot_full_cfg["robot_cfg"]
        j_names = robot_cfg["kinematics"]["cspace"]["joint_names"]
        default_config = robot_cfg["kinematics"]["cspace"]["retract_config"]

        # Initial World Setup
        world_cfg_table = WorldConfig.from_dict(
            load_yaml(join_path(get_world_configs_path(), "collision_table.yml"))
        )
        world_cfg = WorldConfig(cuboid=world_cfg_table.cuboid)
        usd_help.add_world_to_stage(world_cfg, base_frame="/World")
        my_world.scene.add_default_ground_plane()

        # Add Robot
        robot, robot_prim_path = add_robot_to_scene(robot_cfg, my_world)
        
        # --- PhysX 2Pi 修復：在物理重置前，強制設定初始姿勢 ---
        print("正在預設機器人姿勢...")
        if hasattr(robot, "_articulation_view"):
            robot._articulation_view.initialize()
            idx_list = [robot.get_dof_index(x) for x in j_names]
            safe_default_config = np.clip(default_config, -MAX_DRIVE_TARGET, MAX_DRIVE_TARGET)
            robot.set_joint_positions(safe_default_config, idx_list)

        my_world.reset()
        for _ in range(5):
            my_world.step(render=True)

        # IK Solver 初始化
        print("初始化IK求解器...")
        ik_config = IKSolverConfig.load_from_robot_config(
            robot_cfg,
            world_cfg,
            rotation_threshold=0.05,
            position_threshold=0.005,
            num_seeds=20,
            self_collision_check=False,
            self_collision_opt=False,
            tensor_args=tensor_args,
            use_cuda_graph=True,
        )
        ik_solver = IKSolver(ik_config)

        # 預熱
        position_grid_offset = tensor_args.to_device(get_pose_grid(10, 10, 5, 0.5, 0.5, -0.5))
        fk_state = ik_solver.fk(ik_solver.get_retract_config().view(1, -1))
        goal_pose = fk_state.ee_pose
        goal_pose = goal_pose.repeat(position_grid_offset.shape[0])
        goal_pose.position += position_grid_offset
        print("預熱IK求解器...")
        ik_solver.solve_batch(goal_pose)
        print("CuRobo已準備就緒")

        past_pose = None
        target_pose = None
        cmd_plan = None
        cmd_idx = 0
        spheres = None
        physics_initialized = False

        while simulation_app.is_running():
            try:
                my_world.step(render=True)
                if not my_world.is_playing():
                    continue

                step_index = my_world.current_time_step_index
                
                # --- 世界更新邏輯 (深度防禦修正) ---
                if step_index == 50 or step_index % 500 == 0:
                    try:
                        world_res = usd_help.get_obstacles_from_stage(
                            reference_prim_path=robot_prim_path,
                            ignore_substring=[robot_prim_path, "/World/target", "/World/defaultGroundPlane", "/curobo"],
                        )
                        if world_res:
                            new_obstacles = world_res.get_collision_check_world()
                            # 強制檢查 ik_solver 的內部狀態
                            if hasattr(ik_solver, "world_model") and ik_solver.world_model is not None:
                                if new_obstacles and new_obstacles.objects:
                                    ik_solver.update_world(new_obstacles)
                                    print("世界更新成功")
                            else:
                                # 如果內部世界模型遺失，嘗試重建一個
                                print("正在修復 IK Solver 世界模型...")
                                ik_solver.update_world(new_obstacles)
                    except Exception as e:
                        print(f"更新世界時出錯: {e}")

                cube_position, cube_orientation = target.get_world_pose()
                if past_pose is None: past_pose = cube_position
                if target_pose is None: target_pose = cube_position

                sim_js = robot.get_joints_state()
                if sim_js is None:
                    continue
                
                if not physics_initialized:
                    print("物理引擎已成功初始化")
                    physics_initialized = True
                
                sim_js_names = robot.dof_names
                cu_js = JointState(
                    position=tensor_args.to_device(sim_js.positions),
                    velocity=tensor_args.to_device(sim_js.velocities),
                    acceleration=tensor_args.to_device(sim_js.velocities) * 0.0,
                    jerk=tensor_args.to_device(sim_js.velocities) * 0.0,
                    joint_names=sim_js_names,
                )
                cu_js = cu_js.get_ordered_joint_state(ik_solver.kinematics.joint_names)

                if args.visualize_spheres and step_index % 2 == 0:
                    try:
                        sph_list = ik_solver.kinematics.get_robot_as_spheres(cu_js.position)
                        if spheres is None:
                            spheres = []
                            for si, s in enumerate(sph_list[0]):
                                sp = sphere.VisualSphere(
                                    prim_path="/curobo/robot_sphere_" + str(si),
                                    position=np.ravel(s.position),
                                    radius=float(s.radius),
                                    color=np.array([0, 0.8, 0.2]),
                                )
                                spheres.append(sp)
                        else:
                            for si, s in enumerate(sph_list[0]):
                                spheres[si].set_world_pose(position=np.ravel(s.position))
                                spheres[si].set_radius(float(s.radius))
                    except: pass

                if np.linalg.norm(cube_position - target_pose) > 1e-3 and np.linalg.norm(past_pose - cube_position) == 0.0:
                    try:
                        ik_goal = Pose(
                            position=tensor_args.to_device(cube_position),
                            quaternion=tensor_args.to_device([0, 1, 0, 0]),
                        )
                        goal_pose.position[:] = ik_goal.position[:] + position_grid_offset
                        goal_pose.quaternion[:] = ik_goal.quaternion[:]
                        result = ik_solver.solve_batch(goal_pose)
                        
                        if torch.any(result.success):
                            cmd_plan = result.js_solution[result.success]
                            idx_list = [robot.get_dof_index(x) for x in sim_js_names if x in cmd_plan.joint_names]
                            cmd_idx = 0
                        target_pose = cube_position
                    except Exception as e:
                        print(f"執行IK時出錯: {e}")
                
                past_pose = cube_position
                if cmd_plan is not None and step_index % 20 == 0:
                    cmd_state = cmd_plan[cmd_idx]
                    target_pos = np.clip(cmd_state.position.cpu().numpy(), -MAX_DRIVE_TARGET, MAX_DRIVE_TARGET)
                    robot.set_joint_positions(target_pos, idx_list)
                    cmd_idx += 1
                    if cmd_idx >= len(cmd_plan.position):
                        cmd_plan = None
            
            except Exception as e:
                print(f"主迴圈出錯: {e}")
                
        simulation_app.close()
    except Exception as e:
        print(f"程式執行異常: {e}")
        simulation_app.close()

if __name__ == "__main__":
    main()
