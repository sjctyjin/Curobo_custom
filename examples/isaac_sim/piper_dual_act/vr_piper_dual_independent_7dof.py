#!/usr/bin/env python3
"""
VR Dual-Arm Piper Teleoperation (Independant IK + 7-DOF Redundancy)
======================================================================
This script implements 7-DOF control for the 6-DOF Piper arm by utilizing
a virtual 7th joint ("wrist pitch") added to the URDF.

Key Features:
1.  **Redundant IK**: Solves for 7 joints to avoid singularities and flipping.
2.  **Virtual Joint**: The 7th joint absorbs difficult orientations.
3.  **Sim-to-Real Filtering**: Only the first 6 active joints are sent to the
    real robot via ZMQ. The 7th joint is "simulated only".
4.  **Hardware Config**: Matches dual_piper_for_vr.urdf with 'armX_virtual_wrist'.

Usage:
    python vr_piper_dual_independent_7dof.py --robot dual_piper_for_vr.yml
"""

import argparse
import sys
import os
import time
import json
import threading
import socket
import numpy as np
from scipy.spatial.transform import Rotation as R

try:
    import isaacsim
except ImportError:
    pass

from omni.isaac.kit import SimulationApp

# Parse Arguments
parser = argparse.ArgumentParser()
parser.add_argument("--headless_mode", type=str, default=None)
parser.add_argument("--robot", type=str, default="dual_piper.yml")
parser.add_argument("--external_robot_configs_path", type=str, default=None)
args = parser.parse_args()

# Start Simulation App
simulation_app = SimulationApp({"headless": args.headless_mode is not None, "width": "1920", "height": "1080"})

import copy
import torch
from omni.isaac.core import World
from omni.isaac.core.objects import cuboid
from curobo.util_file import get_robot_configs_path, load_yaml
from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel, CudaRobotModelConfig
from curobo.types.base import TensorDeviceType
from curobo.types.state import JointState


# =================================================================================
#  WebSocket Server (Left + Right Controllers)
# =================================================================================
class SimpleWebSocketServer:
    def __init__(self, port=8765):
        self.port = port
        self.latest_data = {"l": None, "r": None, "buttons": {}, "head": None}
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        print(f"🌐 WebSocket Server on port {port}")

    def _run(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("0.0.0.0", self.port))
        server.listen(1)
        while self.running:
            try:
                client, addr = server.accept()
                print(f"🔗 VR Connected: {addr}")
                self._handle_client(client)
            except:
                pass

    def _handle_client(self, client):
        try:
            import re, base64, hashlib
            request = client.recv(1024).decode()
            key_match = re.search(r'Sec-WebSocket-Key: (.+)', request)
            if key_match:
                key = key_match.group(1).strip()
                accept = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
                client.send(f"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\n\r\n".encode())
                client.setblocking(0)
            
            while self.running:
                try:
                    h = client.recv(2)
                    if len(h) < 2: break
                    plen = h[1] & 0x7F
                    if plen == 126:
                        plen = int.from_bytes(client.recv(2), 'big')
                    elif plen == 127:
                        plen = int.from_bytes(client.recv(8), 'big')
                    mask = client.recv(4)
                    if len(mask) < 4: break
                    payload = bytearray()
                    while len(payload) < plen:
                        chunk = client.recv(plen - len(payload))
                        if not chunk: break
                        payload.extend(chunk)
                    
                    if len(payload) == plen:
                        data = bytes(payload[i] ^ mask[i % 4] for i in range(len(payload))).decode()
                        msg = json.loads(data)
                        if msg.get('l'):
                            self.latest_data['l'] = np.array(msg['l']).reshape((4, 4), order='F')
                        if msg.get('r'):
                            self.latest_data['r'] = np.array(msg['r']).reshape((4, 4), order='F')
                        if msg.get('buttons'):
                            self.latest_data['buttons'] = msg['buttons']
                            
                except BlockingIOError:
                    pass
                except:
                    break
                time.sleep(0.001)
                
        except Exception as e:
            print(f"Client Error: {e}")

    def get_data(self):
        return self.latest_data['l'], self.latest_data['r'], self.latest_data['buttons']


# =================================================================================
#  DiffIK Controller (7-DOF Capable)
# =================================================================================
class DiffIKController:
    def __init__(self, num_joints=7, limits=None):
        self.num_joints = num_joints
        self.damping = 0.05
        self.position_gain = 1.0
        self.orientation_gain = 0.05
        self.max_delta_q = 0.1
        self.eps = 1e-4
        self.limits = limits  # (lower, upper) numpy arrays

    def compute_pose_error(self, curr_pos, curr_quat_wxyz, tgt_pos, tgt_quat_wxyz):
        pos_err = (tgt_pos - curr_pos) * self.position_gain
        r_curr = R.from_quat([curr_quat_wxyz[1], curr_quat_wxyz[2], curr_quat_wxyz[3], curr_quat_wxyz[0]])
        r_tgt = R.from_quat([tgt_quat_wxyz[1], tgt_quat_wxyz[2], tgt_quat_wxyz[3], tgt_quat_wxyz[0]])
        rot_vec = (r_tgt * r_curr.inv()).as_rotvec() * self.orientation_gain
        return np.concatenate([pos_err.flatten(), rot_vec])

    def compute_jacobian(self, fk_func, q):
        J = np.zeros((6, self.num_joints))
        p0, q0 = fk_func(q)
        r0 = R.from_quat([q0[1], q0[2], q0[3], q0[0]])
        
        for i in range(self.num_joints):
            q_p = q.copy()
            q_p[i] += self.eps
            p1, q1 = fk_func(q_p)
            r1 = R.from_quat([q1[1], q1[2], q1[3], q1[0]])
            
            J[0:3, i] = (p1 - p0) / self.eps
            J[3:6, i] = (r1 * r0.inv()).as_rotvec() / self.eps
        return J

    def solve(self, J, error, q_curr):
        JJT = J @ J.T + (self.damping**2) * np.eye(6)
        try:
            dq = J.T @ np.linalg.solve(JJT, error)
        except:
            dq = J.T @ np.linalg.lstsq(JJT, error, rcond=None)[0]
        
        dq_norm = np.linalg.norm(dq)
        if dq_norm > self.max_delta_q:
            dq = dq * (self.max_delta_q / dq_norm)
        
        q_new = q_curr + dq
        
        # Enforce Joint Limits
        if self.limits is not None:
            lower, upper = self.limits
            q_new = np.clip(q_new, lower, upper)
            
        return q_new


# =================================================================================
#  Main
# =================================================================================
def main():
    print("="*70)
    print("  VR Dual-Arm Piper 7-DOF Redundant Teleoperation")
    print("  Uses virtual wrist joint to avoid singularities.")
    print("  Right Trigger -> Arm1 (Right) Gripper")
    print("  Left Trigger  -> Arm2 (Left) Gripper")
    print("="*70)
    
    # 1. World Setup
    my_world = World(stage_units_in_meters=1.0)
    my_world.scene.add_default_ground_plane()
    tensor_args = TensorDeviceType()

    # 2. Load dual-arm robot
    def safe_join(p1, p2):
        if isinstance(p2, dict): raise ValueError("Bad path")
        return os.path.normpath(os.path.join(p1, p2))
    
    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    cfg_raw = load_yaml(safe_join(robot_cfg_path, args.robot))
    robot_cfg = cfg_raw.get("robot_cfg", cfg_raw)
    
    # Define 14 Joints (7 per arm)
    # Joints 1-6 are real. Joint 7 is virtual wrist.
    # Note: URDF defines 'arm1_virtual_wrist' and 'arm2_virtual_wrist'
    # We must match the names exactly as they appear in the USD/URDF structure.
    # Assuming Isaac Sim parses them in order: 1,2,3,4,5,6,virtual_wrist
    # We can list them explicitly to be safe.
    
    arm1_joints = [f'arm1_joint{i}' for i in range(1, 7)] + ['arm1_virtual_wrist']
    arm2_joints = [f'arm2_joint{i}' for i in range(1, 7)] + ['arm2_virtual_wrist']
    full_joints = arm1_joints + arm2_joints # 14 joints total (plus grippers handled separately? No, Isaac sets them via articulation)
    
    # NOTE: Does set_joint_positions expect grippers? 
    # Original code had grippers in `full_q`.
    # Let's check original. It had `home_q_arm1` (6) + `home_grip_arm1` (1).
    # Gripper joints in URDF are typically `arm1_joint7` (prismatic) and `arm1_joint8`.
    # AND `arm1_right_gripper_joint` etc?
    # Original code: `full_joints = arm1_joints(1..7)`. That was 7 items.
    # But only 6 were actuated in IK.
    # The 7th item in the list was likely the gripper prismatic joint.
    # If I now insert `virtual_wrist`, I have 8 items per arm (6 real + 1 virtual + 1 gripper).
    # So `full_joints` should ideally include the gripper joint for `set_joint_positions` to work on everything.
    # Original URDF had `arm1_joint7` as gripper.
    # My NEW URDF has `arm1_joint7` (revolute, virtual? No, I renamed it `arm1_virtual_wrist`) AND `arm1_joint7` (prismatic)?
    # NO. Wait. The original 325 line was `arm1_joint7` Type `prismatic`.
    # I inserted the new joint BEFORE `arm1_joint7`? No, I inserted it after `joint6`.
    # So the order in URDF is: J6 -> Virtual -> Gripper(J7) -> Gripper(J8).
    # Isaac Sim likely finds `arm1_virtual_wrist` then `arm1_joint7` (gripper).
    
    # So I should list them all for `set_joint_positions` to be happy?
    # Or just controlled joints?
    # `robot.set_joint_positions` takes a value for EVERY joint in the articulation subset defined by `idx`.
    # `idx = [robot.get_dof_index(n) for n in full_joints]`
    
    # I want to control: 6 Real + 1 Virtual + 1 Gripper (Total 8 per arm).
    # So `full_joints` should have 16 items.
    arm1_control_joints = [f'arm1_joint{i}' for i in range(1, 7)] + ['arm1_virtual_wrist', 'arm1_joint7'] 
    arm2_control_joints = [f'arm2_joint{i}' for i in range(1, 7)] + ['arm2_virtual_wrist', 'arm2_joint7']
    
    full_control_joints = arm1_control_joints + arm2_control_joints
    
    robot_cfg_scene = copy.deepcopy(robot_cfg)
    if "lock_joints" in robot_cfg_scene.get("kinematics", {}):
        robot_cfg_scene["kinematics"]["lock_joints"] = {}
    
    # We don't strictly need to override 'joint_names' in robot_cfg_scene unless CuRobo uses it.
    # But here we are setting up Isaac Sim robot.
    robot_cfg_scene["kinematics"]["cspace"]["joint_names"] = full_control_joints
    
    # Update retarct/weights to 16
    robot_cfg_scene["kinematics"]["cspace"]["retract_config"] = [0.0] * 16
    robot_cfg_scene["kinematics"]["cspace"]["null_space_weight"] = [1.0] * 16
    robot_cfg_scene["kinematics"]["cspace"]["cspace_distance_weight"] = [1.0] * 16
    
    from helper import add_robot_to_scene, add_extensions
    add_extensions(simulation_app, args.headless_mode)
    robot, robot_prim_path = add_robot_to_scene(robot_cfg_scene, my_world)
    
    print(f"✅ Dual-arm robot loaded: {robot_prim_path}")
    
    # 3. Create Independent Kinematics (Still 6-DOF per arm for Base FK)
    piper_cfg_raw = load_yaml(safe_join(robot_cfg_path, "piper.yml"))
    piper_cfg = piper_cfg_raw.get("robot_cfg", piper_cfg_raw)
    single_arm_joints = ['joint1','joint2', 'joint3','joint4' ,'joint5', 'joint6']
    kin_cfg = CudaRobotModelConfig.from_data_dict(piper_cfg, tensor_args)
    kin = CudaRobotModel(kin_cfg)
    
    # Gripper point offset (from dual_piepr.urdf)
    GP_OFFSET = np.array([0, 0, 0.11]) 
    
    def to_numpy(t):
        if hasattr(t, "cpu"):
            return t.cpu().numpy()
        return t

    # Updated 7-DOF FK using Virtual Wrist
    def fk_single_arm(q_7):
        """FK including Virtual 7th Joint (Wrist Pitch)"""
        # 1. Compute 6-DOF Base FK
        q_6 = q_7[:6]
        q_t = tensor_args.to_device(q_6)
        if q_t.dim() == 1:
            q_t = q_t.unsqueeze(0)
        js = JointState(position=q_t, joint_names=single_arm_joints).get_ordered_joint_state(kin.joint_names)
        res = kin.get_state(js.position)
        p_l6 = to_numpy(res.ee_position).flatten()
        q_l6 = to_numpy(res.ee_quaternion).flatten()  # wxyz
        
        # 2. Add Virtual 7th Joint Rotation (Axis Y)
        # Joint 7 aligns with Link 6 frame, rotating around Y
        theta_7 = q_7[6]
        r_l6 = R.from_quat([q_l6[1], q_l6[2], q_l6[3], q_l6[0]]) # wxyz -> xyzw
        r_j7 = R.from_euler('y', theta_7)
        r_total = r_l6 * r_j7
        
        # Position is same (length 0), Orientation changes
        return p_l6, r_total.as_quat()[[3, 0, 1, 2]] # xyzw -> wxyz

    def get_tip_pose(p_l6, q_l6_wxyz):
        """Calculate Tip Pose from Link 6 Pose"""
        # wxyz -> xyzw for scipy
        r = R.from_quat([q_l6_wxyz[1], q_l6_wxyz[2], q_l6_wxyz[3], q_l6_wxyz[0]])
        p_tip = p_l6 + r.as_matrix() @ GP_OFFSET
        return p_tip, q_l6_wxyz # Orientation is same for fixed joint
        
    def get_l6_from_tip(p_tip_world, q_tip_world):
        """Calculate Link 6 Pose from Desired Tip Pose"""
        # p_l6 = p_tip - R * offset
        # wxyz -> xyzw
        r = R.from_quat([q_tip_world[1], q_tip_world[2], q_tip_world[3], q_tip_world[0]])
        p_l6 = p_tip_world - r.as_matrix() @ GP_OFFSET
        return p_l6, q_tip_world # Orientation is same

    
    # Joint Limits: 6 Real + 1 Virtual
    # Virtual Limit: -1.57 to 1.57 (90 deg)
    limits_lower = np.array([-0.6, 0.0, -2.967, -1.745, -1.22, -2.0944, -1.57])
    limits_upper = np.array([0.6, 3.14, 0.0, 1.745, 1.22, 2.0944, 1.57])
    
    ik_arm1 = DiffIKController(7, limits=(limits_lower, limits_upper))
    ik_arm2 = DiffIKController(7, limits=(limits_lower, limits_upper))
    
    t_arm1 = cuboid.VisualCuboid("/World/target_arm1", position=np.array([0.4, -0.01, 0.4]), size=0.04, color=np.array([1, 0, 0]))
    t_arm2 = cuboid.VisualCuboid("/World/target_arm2", position=np.array([0.4, 0.01, 0.4]), size=0.04, color=np.array([0, 0, 1]))
    
    map_matrix = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
    ws = SimpleWebSocketServer()
    # Home Configurations
    # Arm1 (Left) in Sim = User arm1 (Y positive)
    HOME_POSE_ARM1_ROS_POS = np.array([0.4, -0.01, 0.4])
    # HOME_POSE_ARM1_ROS_QUAT = np.array([0.544, 0.445, 0.450, 0.551]) # xyzw
    HOME_POSE_ARM1_ROS_QUAT = np.array([0.069, 0.699, -0.073, 0.708]) # xyzw

    # Arm2 (Right) in Sim = User arm2 (Y negative)
    HOME_POSE_ARM2_ROS_POS = np.array([0.4, 0.01, 0.4])
    HOME_POSE_ARM2_ROS_QUAT = np.array([-0.072, 0.717, 0.069, 0.690]) # xyzw
    # HOME_POSE_ARM2_ROS_QUAT = np.array([-0.070, 0.699, 0.071, 0.708]) # xyzw

    # Initial Joint Guesses (for start-up)
    # Added 7th joint (0.0)
    home_q_arm1 = np.array([0.2, 1.0, -1.2, 0.0, 0.35, 0.0, 0.0])
    home_grip_arm1 = -0.04
    
    home_q_arm2 = np.array([-0.2, 1.0, -1.2, 0.0, 0.35, 0.0, 0.0])
    home_grip_arm2 = -0.04
    
    # Full Home: 7 (Arm1) + 1 (Grip1) + 7 (Arm2) + 1 (Grip2) = 16 elements
    full_home_q = np.concatenate([home_q_arm1, [home_grip_arm1], home_q_arm2, [home_grip_arm2]])

    active = False
    ref_vr = {'arm1': {'pos': None, 'rot': None}, 'arm2': {'pos': None, 'rot': None}}
    # ref_ee will store the IDEAL Home World Pose
    ref_ee = {'arm1': {'pos': None, 'rot': None}, 'arm2': {'pos': None, 'rot': None}}
    
    q_arm1 = home_q_arm1.copy() # Start from Home, not Zero
    q_arm2 = home_q_arm2.copy()
    grip_arm1 = home_grip_arm1
    grip_arm2 = home_grip_arm2
    
    J_arm1, J_arm2 = None, None
    debug_counter = 0
    step = 0

    
    # --- Frame Transforms ---
    # Arm1: xyz="0.0075 0.205 1.23" rpy="3.14 0 0" (Left, Upside Down)
    T_world_base1 = np.eye(4)
    T_world_base1[:3, 3] = [0.0075, 0.205, 1.23]
    T_world_base1[:3, :3] = R.from_euler('xyz', [3.14, 0, 0]).as_matrix()
    T_base1_world = np.linalg.inv(T_world_base1)
    
    # Arm2: xyz="0.0075 -0.205 1.23" rpy="3.14 0 0" (Right, Upside Down)
    T_world_base2 = np.eye(4)
    T_world_base2[:3, 3] = [0.0075, -0.205, 1.23]
    T_world_base2[:3, :3] = R.from_euler('xyz', [3.14, 0, 0]).as_matrix()
    T_base2_world = np.linalg.inv(T_world_base2)

    # --- Pre-calculate IDEAL World Home Poses (Anchors) ---
    T_b_g1 = np.eye(4)
    T_b_g1[:3, 3] = HOME_POSE_ARM1_ROS_POS # [0.159, -0.173, 1.1]
    T_b_g1[:3, :3] = R.from_quat(HOME_POSE_ARM1_ROS_QUAT).as_matrix()
    T_w_g1 = T_world_base1 @ T_b_g1
    ref_ee['arm1'] = {
        'pos': T_w_g1[:3, 3],
        'rot': R.from_matrix(T_w_g1[:3, :3])
    }
    # Convert to wxyz for Isaac Visual Marker
    q1_w_xyzw = ref_ee['arm1']['rot'].as_quat()
    q1_w_wxyz = np.array([q1_w_xyzw[3], q1_w_xyzw[0], q1_w_xyzw[1], q1_w_xyzw[2]])

    T_b_g2 = np.eye(4)
    T_b_g2[:3, 3] = HOME_POSE_ARM2_ROS_POS # [0.159, 0.173, 1.1]
    T_b_g2[:3, :3] = R.from_quat(HOME_POSE_ARM2_ROS_QUAT).as_matrix()
    T_w_g2 = T_world_base2 @ T_b_g2
    ref_ee['arm2'] = {
        'pos': T_w_g2[:3, 3],
        'rot': R.from_matrix(T_w_g2[:3, :3])
    }
    q2_w_xyzw = ref_ee['arm2']['rot'].as_quat()
    q2_w_wxyz = np.array([q2_w_xyzw[3], q2_w_xyzw[0], q2_w_xyzw[1], q2_w_xyzw[2]])
    
    def transform_target_to_local(tgt_pos_w, tgt_quat_w, T_base_world):
        T_world_tgt = np.eye(4)
        T_world_tgt[:3, 3] = tgt_pos_w
        T_world_tgt[:3, :3] = R.from_quat(tgt_quat_w).as_matrix() 
        T_local_tgt = T_base_world @ T_world_tgt
        p_local = T_local_tgt[:3, 3]
        r_local = R.from_matrix(T_local_tgt[:3, :3])
        q_local_xyzw = r_local.as_quat()
        q_local_wxyz = np.array([q_local_xyzw[3], q_local_xyzw[0], q_local_xyzw[1], q_local_xyzw[2]])
        return p_local, q_local_wxyz

    # --- Piper Real Robot Interface removed (Moved to lerobot_bridge.py on Ubuntu) ---
    real_active = False # Keep flag for UI logic, but it now just toggles a visual state
    prev_x = False

    # =========================================================================
    # ZMQ Publisher (for LeRobot Sim2Real)
    # =========================================================================
    import zmq
    context = zmq.Context()
    socket_pub = context.socket(zmq.PUB)
    try:
        socket_pub.bind("tcp://*:5555")
        print("📡 ZMQ Publisher started on port 5555")
    except Exception as e:
        print(f"⚠️ ZMQ Bind Action Failed: {e}")

    print("🚀 Ready. Press A to Reset/Start.")
    my_world.play()
    
    while simulation_app.is_running():
        my_world.step(render=True)
        if not my_world.is_playing():
            continue
        
        step += 1
        
        if step < 30:
            if step == 1:
                robot._articulation_view.initialize()
            idx = [robot.get_dof_index(n) for n in full_control_joints]
            robot.set_joint_positions(full_home_q, idx)
            continue
        
        # Read VR Inputs
        vr_L, vr_R, btns = ws.get_data()
        
        # Helper for World Pose Calculation
        def get_w_p_q(p_l, q_l, T_w_b):
            T_b_ee = np.eye(4)
            T_b_ee[:3, 3] = p_l
            r = R.from_quat([q_l[1], q_l[2], q_l[3], q_l[0]])
            T_b_ee[:3, :3] = r.as_matrix()
            T_w_ee = T_w_b @ T_b_ee
            return T_w_ee[:3, 3], R.from_matrix(T_w_ee[:3, :3]).as_quat()

        # Update Visuals and State when IDLE
        if not active:
             # Keep markers fixed at the ROS Home Poses instead of snapping to joints
             t_arm1.set_world_pose(ref_ee['arm1']['pos'], q1_w_wxyz) 
             t_arm2.set_world_pose(ref_ee['arm2']['pos'], q2_w_wxyz)

        # Triggers
        trig_val_R = 0.0
        trig_val_L = 0.0
        for k, v in btns.items():
            k_lower = k.lower()
            if 'trig' in k_lower:
                val = v[0] if isinstance(v, (list, np.ndarray)) else v
                if 'left' in k_lower: trig_val_L = float(val)
                elif 'right' in k_lower: trig_val_R = float(val)
        grip_arm1 = -0.09 * (1.0 - trig_val_L)
        grip_arm2 = -0.09 * (1.0 - trig_val_R)

        # Reset B
        if btns.get('B'):
            print("🔴 RESET (B) Triggered: Returning to Home Pose")
            active = False
            q_arm1 = home_q_arm1.copy()
            q_arm2 = home_q_arm2.copy()
            grip_arm1 = home_grip_arm1
            grip_arm2 = home_grip_arm2
            idx = np.array([robot.get_dof_index(n) for n in full_control_joints], dtype=int)
            robot.set_joint_positions(full_home_q, idx)
            # Send FULL HOME to bridge? Bridge expects 6 joints. Filter it.
            q1_6d = home_q_arm1[:6]
            q2_6d = home_q_arm2[:6]
            real_target = np.concatenate([q1_6d, [grip_arm1], q2_6d, [grip_arm2]])
            
            socket_pub.send_json({"action": real_target.tolist(), "reset": True, "real_active": real_active, "time": time.time()})
            continue

        # Toggle Real following with X (Logic Only - sends flag via ZMQ)
        if btns.get('X') and not prev_x:
            real_active = not real_active
            print(f"{'🟢' if real_active else '🔴'} Real-World Following Flag: {'ENABLED' if real_active else 'DISABLED'}")
        prev_x = btns.get('X', False)

        # Activate A
        if btns.get('A') and not active:
            active = True
            print("🟢 Activated! Anchoring to ROS Home Pose")
            # ref_ee is already set to ROS Home Poses during initialization
            if vr_R is not None:
                # Right controller drives Arm 2 (Right)
                ref_vr['arm2'] = {'pos': vr_R[:3, 3].copy(), 'rot': R.from_matrix(vr_R[:3, :3])}
            if vr_L is not None:
                # Left controller drives Arm 1 (Left)
                ref_vr['arm1'] = {'pos': vr_L[:3, 3].copy(), 'rot': R.from_matrix(vr_L[:3, :3])}
            J_arm1, J_arm2 = None, None

        if active:
            debug_counter += 1

            # --- ARM 2 (Right Controller -> Arm 2) ---
            if vr_R is not None and 'pos' in ref_vr['arm2']:
                d_pos_vr = (vr_R[:3, 3] - ref_vr['arm2']['pos']) * 1.5
                tgt_tip_p_world = ref_ee['arm2']['pos'] + (map_matrix @ d_pos_vr)
                curr_vr_rot = R.from_matrix(vr_R[:3, :3])
                d_rot = curr_vr_rot * ref_vr['arm2']['rot'].inv()
                rot_vec = map_matrix @ d_rot.as_rotvec()
                tgt_tip_q_world = (R.from_rotvec(rot_vec) * ref_ee['arm2']['rot']).as_quat()
                t_arm2.set_world_pose(tgt_tip_p_world, tgt_tip_q_world)
                tgt_l6_p_world, tgt_l6_q_world = get_l6_from_tip(tgt_tip_p_world, tgt_tip_q_world)
                p_loc, q_loc_wxyz = transform_target_to_local(tgt_l6_p_world, tgt_l6_q_world, T_base2_world)
                p_arm2_local, r_arm2_local = fk_single_arm(q_arm2)
                if J_arm2 is None or step % 5 == 0:
                    J_arm2 = ik_arm2.compute_jacobian(fk_single_arm, q_arm2)
                err = ik_arm2.compute_pose_error(p_arm2_local, r_arm2_local, p_loc, q_loc_wxyz)
                q_arm2 = ik_arm2.solve(J_arm2, err, q_arm2)

            # --- ARM 1 (Left Controller -> Arm 1) ---
            if vr_L is not None and 'pos' in ref_vr['arm1']:
                d_pos_vr = (vr_L[:3, 3] - ref_vr['arm1']['pos']) * 1.5
                tgt_tip_p_world = ref_ee['arm1']['pos'] + (map_matrix @ d_pos_vr)
                curr_vr_rot = R.from_matrix(vr_L[:3, :3])
                d_rot = curr_vr_rot * ref_vr['arm1']['rot'].inv()
                rot_vec = map_matrix @ d_rot.as_rotvec()
                tgt_tip_q_world = (R.from_rotvec(rot_vec) * ref_ee['arm1']['rot']).as_quat()
                t_arm1.set_world_pose(tgt_tip_p_world, tgt_tip_q_world)
                tgt_l6_p_world, tgt_l6_q_world = get_l6_from_tip(tgt_tip_p_world, tgt_tip_q_world)
                p_loc, q_loc_wxyz = transform_target_to_local(tgt_l6_p_world, tgt_l6_q_world, T_base1_world)
                p_arm1_local, r_arm1_local = fk_single_arm(q_arm1)
                if J_arm1 is None or step % 5 == 0:
                    J_arm1 = ik_arm1.compute_jacobian(fk_single_arm, q_arm1)
                err = ik_arm1.compute_pose_error(p_arm1_local, r_arm1_local, p_loc, q_loc_wxyz)
                q_arm1 = ik_arm1.solve(J_arm1, err, q_arm1)

            # Apply full 16-DOF Target (8 per arm)
            full_q_target = np.concatenate([
                q_arm1, [grip_arm1], 
                q_arm2, [grip_arm2]
            ])
            idx = np.array([robot.get_dof_index(n) for n in full_control_joints], dtype=int)
            robot.set_joint_positions(full_q_target, idx)
            
            # ZMQ Send Action with Real-Active Flag (FILTERED)
            # Filter to send ONLY 6 joints per arm (Real Robot is 6-DOF)
            # full_q_target is: [7xArm1, 1xGrip1, 7xArm2, 1xGrip2]
            # We want: [6xArm1, 1xGrip1, 6xArm2, 1xGrip2]
            q1_6d = q_arm1[:6] # 7 -> 6
            q2_6d = q_arm2[:6]
            
            # Reconstruct 14-element array for Bridge
            real_target = np.concatenate([q1_6d, [grip_arm1], q2_6d, [grip_arm2]])
            
            if socket_pub:
                socket_pub.send_json({
                    "action": real_target.tolist(), 
                    "real_active": real_active, # Send the X-button state to Ubuntu
                    "time": time.time()
                })
                
            # --- REAL ROBOT OUTPUT REMOVED (Handled by Ubuntu Bridge) ---
            
            # Debug Output
            
            # Debug Output
            if debug_counter % 60 == 0:
                print(f"  Grip1 (R): {grip_arm1:.3f} | Grip2 (L): {grip_arm2:.3f}")
                
            if debug_counter % 120 == 0:
                print(f"\n📊 Full 14-DOF Transmitted Output (Filtered from 16-DOF):")
                print(f"{np.array2string(real_target, precision=4, separator=', ')}\n")
    
    simulation_app.close()


if __name__ == "__main__":
    main()
