#!/usr/bin/env python3
# multi_arm_reacher_mpc.py
# NVIDIA CORPORATION & AFFILIATES. Dual‐arm MPC version of multi_arm_reacher.py

import argparse
import numpy as np
import torch
from omni.isaac.kit import SimulationApp
from omni.isaac.core import World
from omni.isaac.core.objects import cuboid, sphere
from omni.isaac.core.utils.types import ArticulationAction
from curobo.util.logger import setup_curobo_logger
from curobo.util.usd_helper import UsdHelper
from curobo.geom.sdf.world import CollisionCheckerType
from curobo.geom.types import WorldConfig
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from curobo.types.robot import JointState as RobotJointState
from curobo.rollout.rollout_base import Goal
from curobo.util_file import (
    get_robot_configs_path,
    get_world_configs_path,
    join_path,
    load_yaml,
)
from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig
from curobo.collision import CollisionScene
from helper import add_extensions, add_robot_to_scene

class DualArmMpcSolver(MpcSolver):
    def __init__(self, robot_cfg, world_cfg=None, **cfg_kwargs):
        mpc_cfg = MpcSolverConfig.load_from_robot_config(
            robot_cfg,
            world_cfg,
            **cfg_kwargs
        )
        mpc_cfg.self_collision_check = True
        super().__init__(mpc_cfg)
        if world_cfg is not None:
            self.coll_checker = CollisionScene(self.robot_model)
            self.coll_checker.load_from_world_cfg(world_cfg)
            self.register_collision_checker(self.coll_checker)

    def plan_once(self, pose1: Pose, pose2: Pose, current_state: RobotJointState, max_attempts=3):
        combined_pose = Pose.cat([pose1, pose2])
        goal = Goal(
            current_state=current_state,
            goal_state=current_state,
            goal_pose=combined_pose
        )
        buf = self.setup_solve_single(goal, batch_size=1)
        self.update_goal(buf)
        return self.step(current_state, max_attempts=max_attempts)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless_mode", type=str, default=None)
    parser.add_argument("--visualize_spheres", action="store_true", default=False)
    parser.add_argument("--robot", type=str, default="dual_piper.yml")
    return parser.parse_args()


def draw_points(rollouts: torch.Tensor):
    if rollouts is None:
        return
    try:
        from omni.isaac.debug_draw import _debug_draw
    except ImportError:
        from isaacsim.util.debug_draw import _debug_draw
    draw = _debug_draw.acquire_debug_draw_interface()
    draw.clear_points()
    pts = rollouts.cpu().numpy()
    b, h, _ = pts.shape
    colors = [(1.0 - (i+1)/b, 0.3*(i+1)/b, 0.0, 0.1) for i in range(b) for _ in range(h)]
    draw.draw_points(list(map(tuple, pts.reshape(-1,3))), colors, [10.0]*(b*h))


def main():
    args = parse_args()
    simulation_app = SimulationApp({"headless": args.headless_mode is not None})
    my_world = World(stage_units_in_meters=1.0)
    stage = my_world.stage
    stage.DefinePrim("/World", "Xform")
    my_world.scene.add_default_ground_plane()

    setup_curobo_logger("warn")
    usd_helper = UsdHelper()
    tensor_args = TensorDeviceType()

    # create dual targets
    target1 = cuboid.VisualCuboid(
        "/World/target1",
        position=np.array([0.5, -0.2, 0.5]),
        orientation=np.array([0,1,0,0]),
        color=np.array([1,0,0]),
        size=0.05
    )
    target2 = cuboid.VisualCuboid(
        "/World/target2",
        position=np.array([0.5, 0.2, 0.5]),
        orientation=np.array([0,1,0,0]),
        color=np.array([0,0,1]),
        size=0.05
    )

    # load configs
    robot_cfg = load_yaml(join_path(get_robot_configs_path(), args.robot))["robot_cfg"]
    world_cfg = load_yaml(join_path(get_world_configs_path(), "collision_table.yml"))
    world_cfg = world_cfg.get("world_cfg", world_cfg)

    # add robot
    robot, robot_prim = add_robot_to_scene(robot_cfg, my_world)
    articulation = robot.get_articulation_controller()
    articulation.initialize(
        robot._articulation_view if hasattr(robot, '_articulation_view') else robot._articulation_handle
    )

    # prepare solver
    cfg_kwargs = dict(
        use_cuda_graph=True,
        collision_checker_type=CollisionCheckerType.MESH,
        use_mppi=False,
        store_rollouts=True,
        step_dt=0.02,
    )
    solver = DualArmMpcSolver(robot_cfg, world_cfg, **cfg_kwargs)
    solver.set_weights(pos=1.0, ori=0.5, smooth=0.1, collision=10.0)

    past1 = past2 = None
    cmd_plan = None
    cmd_idx = 0
    step = 0

    try:
        while simulation_app.is_running():
            my_world.step(render=True)
            if not my_world.is_playing():
                continue
            step += 1

            # update world periodically
            if step % 500 == 0:
                obstacles = usd_helper.get_obstacles_from_stage(
                    only_paths=["/World"], reference_prim_path=robot_prim, ignore_substring=[robot_prim]
                ).get_collision_check_world()
                solver.coll_checker.load_collision_model(obstacles)

            # get current target poses
            p1, q1 = target1.get_world_pose()
            p2, q2 = target2.get_world_pose()
            moved = past1 is None or np.linalg.norm(p1 - past1)>1e-3 or np.linalg.norm(p2 - past2)>1e-3
            if moved:
                pose1 = Pose(position=tensor_args.to_device(p1), quaternion=tensor_args.to_device(q1))
                pose2 = Pose(position=tensor_args.to_device(p2), quaternion=tensor_args.to_device(q2))

                sim_js = robot.get_joints_state()
                cu_js = RobotJointState(
                    position=tensor_args.to_device(sim_js.positions),
                    velocity=torch.zeros_like(tensor_args.to_device(sim_js.velocities)),
                    acceleration=torch.zeros_like(tensor_args.to_device(sim_js.velocities)),
                    jerk=torch.zeros_like(tensor_args.to_device(sim_js.velocities)),
                    joint_names=sim_js.joint_names,
                ).get_ordered_joint_state(solver.rollout_fn.joint_names)
                current_state = cu_js.clone()

                result = solver.plan_once(pose1, pose2, current_state, max_attempts=3)
                if result.status.is_success():
                    js = result.js_action.position.squeeze(0).cpu().numpy()
                    arm1_js, arm2_js = js[:6], js[6:]
                else:
                    print(f"MPC failed: {result.status}")
                    arm1_js = arm2_js = None
                past1, past2 = p1.copy(), p2.copy()

            # apply if available
            if 'arm1_js' in locals() and arm1_js is not None:
                actions = np.concatenate([arm1_js, arm2_js])
                idxs = [robot.get_dof_index(n) for n in solver.rollout_fn.joint_names]
                art_action = ArticulationAction(actions, joint_indices=idxs)
                articulation.apply_action(art_action)

            # visualize MPC rollouts
            draw_points(solver.get_visual_rollouts())

    except KeyboardInterrupt:
        pass
    finally:
        simulation_app.close()

if __name__ == '__main__':
    main()
