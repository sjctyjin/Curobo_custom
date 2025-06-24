#!/usr/bin/env python3
try:
    # Third Party
    import isaacsim
except ImportError:
    pass



import torch

a = torch.zeros(4, device="cuda:0")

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
# 添加WebSocket参数
parser.add_argument("--enable_rosbridge", action="store_true", default=False, help="启用ROSBridge WebSocket发送")
parser.add_argument("--rosbridge_host", type=str, default="192.168.1.125", help="ROSBridge服务器主机")
parser.add_argument("--rosbridge_port", type=int, default=9090, help="ROSBridge服务器端口")
parser.add_argument("--rosbridge_topic", type=str, default="/joint_custom_state", help="ROS关节状态话题")
parser.add_argument("--frame_id", type=str, default="piper_single", help="消息头中的frame_id")
parser.add_argument("--print_interval", type=int, default=100, help="打印间隔（步数）")
parser.add_argument("--fix_joint6", action="store_true", default=False, help="将joint6的值固定为0")
args = parser.parse_args()
from omni.isaac.kit import SimulationApp
simulation_app = SimulationApp(
    {
        "headless": args.headless_mode is not None,
        "width": "1920",
        "height": "1080",
    }
)

import numpy as np
from omni.isaac.kit import SimulationApp
from omni.isaac.core import World
from omni.isaac.core.objects import cuboid
from omni.isaac.core.utils.types import ArticulationAction
from curobo.types.math import Pose
from curobo.types.base import TensorDeviceType
from curobo.types.state import JointState
from curobo.util.usd_helper import UsdHelper
from curobo.util.logger import setup_curobo_logger
from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig
from curobo.util_file import get_robot_configs_path, get_world_configs_path, join_path, load_yaml
from curobo.geom.types import WorldConfig
from curobo.geom.sdf.world import CollisionCheckerType
from helper import add_robot_to_scene, add_extensions


def main():
    simulation_app = SimulationApp({"headless": False})
    world = World(stage_units_in_meters=1.0)
    stage = world.stage
    stage.DefinePrim("/World", "Xform")
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    world.scene.add_default_ground_plane()

    target1 = cuboid.VisualCuboid("/World/target_arm1", position=np.array([0.5, 0.2, 0.5]), orientation=np.array([0, 1, 0, 0]), size=0.05)
    target2 = cuboid.VisualCuboid("/World/target_arm2", position=np.array([0.5, -0.2, 0.5]), orientation=np.array([0, 1, 0, 0]), size=0.05)

    setup_curobo_logger("warn")
    usd_helper = UsdHelper()
    tensor_args = TensorDeviceType()

    robot_cfg = load_yaml(join_path(get_robot_configs_path(), "dual_piper.yml"))['robot_cfg']
    robot, robot_prim_path = add_robot_to_scene(robot_cfg, world)
    controller = robot.get_articulation_controller()
    controller.initialize(robot._articulation_view)

    world_cfg = WorldConfig.from_dict(load_yaml(join_path(get_world_configs_path(), "collision_table.yml")))

    mpc_config = MpcSolverConfig.load_from_robot_config(
        robot_cfg,
        world_cfg,
        use_cuda_graph=True,
        self_collision_check=True,
        collision_checker_type=CollisionCheckerType.MESH,
        step_dt=0.03,
    )
    mpc = MpcSolver(mpc_config)

    world.reset()
    usd_helper.load_stage(world.stage)
    add_extensions(simulation_app)

    while simulation_app.is_running():
        world.step(render=True)
        if not world.is_playing():
            continue

        sim_js = robot.get_joints_state()
        if sim_js is None:
            continue

        sim_js_names = robot.dof_names
        cu_js = JointState(
            position=tensor_args.to_device(sim_js.positions),
            velocity=torch.zeros_like(tensor_args.to_device(sim_js.velocities)),
            acceleration=torch.zeros_like(tensor_args.to_device(sim_js.velocities)),
            jerk=torch.zeros_like(tensor_args.to_device(sim_js.velocities)),
            joint_names=sim_js_names,
        ).get_ordered_joint_state(mpc.rollout_fn.joint_names)

        pos1, quat1 = target1.get_world_pose()
        pos2, quat2 = target2.get_world_pose()

        pose_arm1 = Pose(position=tensor_args.to_device(pos1), quaternion=tensor_args.to_device(quat1))
        pose_arm2 = Pose(position=tensor_args.to_device(pos2), quaternion=tensor_args.to_device(quat2))

        link_poses = {
            "arm1_link6": pose_arm1,
            "arm2_link6": pose_arm2
        }

        mpc_result = mpc.step(cu_js, link_poses=link_poses, max_attempts=2)
        if not mpc_result.success.item():
            continue

        cmd_state_full = mpc_result.js_action
        common_js = [x for x in sim_js_names if x in cmd_state_full.joint_names]
        idx_list = [robot.get_dof_index(x) for x in common_js]

        cmd_state = cmd_state_full.get_ordered_joint_state(common_js)
        joint_positions = cmd_state.position.view(-1).cpu().numpy()

        controller.apply_action(ArticulationAction(joint_positions, joint_indices=idx_list))


if __name__ == "__main__":
    main()
