#!/usr/bin/env python3
"""
Automated DiffIK Reaching Demo
示範如何使用 DiffIK 進行自動化抓取，取代 MotionGen (在無障礙物情況下)
"""

import argparse
import numpy as np
import torch
import time
from scipy.spatial.transform import Rotation as R

try:
    import isaacsim
except ImportError:
    pass

from omni.isaac.kit import SimulationApp

# 解析參數
parser = argparse.ArgumentParser()
parser.add_argument("--headless_mode", type=str, default=None)
parser.add_argument("--robot", type=str, default="cr10_ial.yml")
parser.add_argument("--external_robot_configs_path", type=str, default=None)
args = parser.parse_args()

# 啟動 Simulation App
simulation_app = SimulationApp({"headless": args.headless_mode is not None, "width": "1920", "height": "1080"})

from omni.isaac.core import World
from omni.isaac.core.objects import cuboid
from omni.isaac.core.utils.types import ArticulationAction
from curobo.util.usd_helper import UsdHelper
from curobo.util_file import get_robot_configs_path, join_path, load_yaml
from curobo.types.base import TensorDeviceType
from curobo.types.robot import JointState as RobotJointState
from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig
from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel, CudaRobotModelConfig
from curobo.types.robot import JointState

from helper import add_extensions, add_robot_to_scene

# =================================================================================
#  DiffIK Controller (Copy from vr_diffik_teleop.py)
# =================================================================================
class DifferentialIKController:
    def __init__(
        self, 
        num_joints: int = 6,
        damping: float = 0.05,
        position_gain: float = 2.0, # 稍微調高增益以加快自動化速度
        orientation_gain: float = 1.0,
        max_delta_q: float = 0.1,
        device: str = "cuda:0"
    ):
        self.num_joints = num_joints
        self.damping = damping
        self.position_gain = position_gain
        self.orientation_gain = orientation_gain
        self.max_delta_q = max_delta_q
        self.device = device
        self.eps = 1e-4
        
    def compute_pose_error(self, current_pos, current_quat, target_pos, target_quat):
        # Position Error
        pos_error = (target_pos - current_pos) * self.position_gain
        
        # Orientation Error
        current_r = R.from_quat([current_quat[1], current_quat[2], current_quat[3], current_quat[0]])
        target_r = R.from_quat([target_quat[1], target_quat[2], target_quat[3], target_quat[0]])
        error_r = target_r * current_r.inv()
        ori_error = error_r.as_rotvec() * self.orientation_gain
        
        return np.concatenate([pos_error.flatten(), ori_error])
    
    def compute_jacobian_numerical(self, fk_func, current_joints):
        jacobian = np.zeros((6, self.num_joints))
        pos0, quat0 = fk_func(current_joints)
        r0 = R.from_quat([quat0[1], quat0[2], quat0[3], quat0[0]])
        
        for i in range(self.num_joints):
            joints_perturbed = current_joints.copy()
            joints_perturbed[i] += self.eps
            pos1, quat1 = fk_func(joints_perturbed)
            r1 = R.from_quat([quat1[1], quat1[2], quat1[3], quat1[0]])
            
            jacobian[0:3, i] = (pos1 - pos0) / self.eps
            r_diff = r1 * r0.inv()
            jacobian[3:6, i] = r_diff.as_rotvec() / self.eps
            
        return jacobian
    
    def solve(self, jacobian, pose_error, current_joints):
        J = jacobian
        λ = self.damping
        JJT = J @ J.T + (λ ** 2) * np.eye(6)
        
        try:
            x = np.linalg.solve(JJT, pose_error)
            delta_q = J.T @ x
        except np.linalg.LinAlgError:
            delta_q = J.T @ np.linalg.lstsq(JJT, pose_error, rcond=None)[0]
        
        delta_q_norm = np.linalg.norm(delta_q)
        if delta_q_norm > self.max_delta_q:
            delta_q = delta_q * (self.max_delta_q / delta_q_norm)
            
        return current_joints + delta_q

# =================================================================================
#  Main Helper
# =================================================================================
def main():
    my_world = World(stage_units_in_meters=1.0)
    stage = my_world.stage
    xform = stage.DefinePrim("/World", "Xform")
    stage.SetDefaultPrim(xform)
    stage.DefinePrim("/curobo", "Xform")
    my_world.scene.add_default_ground_plane()

    # Visual Marker (Target)
    target_marker = cuboid.VisualCuboid("/World/target", position=np.array([0.5, 0, 0.5]),
                                  orientation=np.array([1, 0, 0, 0]), color=np.array([0, 1, 0]), size=0.03)

    tensor_args = TensorDeviceType()
    
    # Robot Config
    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    robot_cfg = load_yaml(join_path(robot_cfg_path, args.robot))
    if "robot_cfg" in robot_cfg: robot_cfg = robot_cfg["robot_cfg"]
    
    j_names = robot_cfg["kinematics"]["cspace"]["joint_names"]
    default_config = robot_cfg["kinematics"]["cspace"]["retract_config"]
    num_joints = len(j_names)

    add_extensions(simulation_app, args.headless_mode)
    
    # Load Robot
    robot, robot_prim_path = add_robot_to_scene(robot_cfg, my_world)
    articulation_controller = robot.get_articulation_controller()
    
    # Initialize CuRobo for FK
    kin_config = CudaRobotModelConfig.from_data_dict(robot_cfg, tensor_args)
    kinematics_model = CudaRobotModel(kin_config)
    
    # Initialize DiffIK
    diff_ik = DifferentialIKController(num_joints=num_joints)
    
    my_world.reset()

    # FK Helper
    def compute_fk(q_np):
        q_tensor = tensor_args.to_device(q_np)
        if q_tensor.dim() == 1: q_tensor = q_tensor.unsqueeze(0)
        
        js = JointState(position=q_tensor, joint_names=j_names).get_ordered_joint_state(kinematics_model.joint_names)
        fk_res = kinematics_model.get_state(js.position)
        
        return fk_res.ee_position.cpu().numpy().flatten(), fk_res.ee_quaternion.cpu().numpy().flatten()

    # =================================================================================
    #  Automated State Machine
    # =================================================================================
    # Define Targets (Cycle)
    # 0: Home
    # 1: Pre-Grasp (Above)
    # 2: Grasp (Down)
    # 3: Lift (Up)
    
    targets = [
        {"pos": np.array([0.5, 0.0, 0.4]), "quat": np.array([0, 1, 0, 0]), "wait": 50}, # Pre-Grasp
        {"pos": np.array([0.5, 0.0, 0.2]), "quat": np.array([0, 1, 0, 0]), "wait": 50}, # Grasp
        {"pos": np.array([0.5, 0.0, 0.5]), "quat": np.array([0, 1, 0, 0]), "wait": 50}, # Lift
        {"pos": np.array([0.4, 0.3, 0.5]), "quat": np.array([0, 1, 0, 0]), "wait": 50}, # Move Side
    ]
    
    current_target_idx = 0
    wait_counter = 0
    step = 0
    
    goal_pos = targets[0]["pos"]
    goal_quat = targets[0]["quat"] # wxyz
    
    print("🚀 Auto-Reach Demo Started")
    
    J = None # Initialize Cache

    while simulation_app.is_running():
        my_world.step(render=True)
        if not my_world.is_playing(): continue
        
        step += 1
        if step <= 10:
            if step == 1: robot._articulation_view.initialize()
            idx_list = [robot.get_dof_index(x) for x in j_names]
            robot.set_joint_positions(default_config, idx_list)
            continue
            
        # 1. Get State
        sim_js = robot.get_joints_state()
        current_q = sim_js.positions[:num_joints]
        curr_pos, curr_quat = compute_fk(current_q)
        
        # 2. Check if reached
        dist = np.linalg.norm(curr_pos - goal_pos)
        if dist < 0.01:
            wait_counter += 1
            if wait_counter > targets[current_target_idx]["wait"]:
                # Next Target
                current_target_idx = (current_target_idx + 1) % len(targets)
                goal_pos = targets[current_target_idx]["pos"]
                goal_quat = targets[current_target_idx]["quat"]
                wait_counter = 0
                print(f"🎯 Moving to Target {current_target_idx}: {goal_pos}")
                
        # 3. Compute DiffIK
        # Jacobian Update (Every 3 steps or if not initialized)
        if J is None or step % 3 == 0:
            J = diff_ik.compute_jacobian_numerical(compute_fk, current_q)
            
        # Solve
        pose_error = diff_ik.compute_pose_error(curr_pos, curr_quat, goal_pos, goal_quat)
        next_q = diff_ik.solve(J, pose_error, current_q)
        
        # 4. Apply
        idx_list = [robot.get_dof_index(x) for x in j_names]
        art_action = ArticulationAction(next_q, joint_indices=idx_list)
        articulation_controller.apply_action(art_action)
        
        # Teleport visual marker
        r_tgt = R.from_quat([goal_quat[1], goal_quat[2], goal_quat[3], goal_quat[0]])
        target_marker.set_world_pose(position=goal_pos, orientation=np.array([goal_quat[1], goal_quat[2], goal_quat[3], goal_quat[0]]))

    simulation_app.close()

if __name__ == "__main__":
    main()
