#!/usr/bin/env python3
"""
VR Dual-Arm OpenArm Teleoperation (Independent IK)
==================================================
Adapted from Piper 7-DOF script for OpenArm (Native 7-DOF).

Key Features:
1.  **Independent IK**: Solves for 7 joints per arm independently.
2.  **Native 7-DOF**: Uses OpenArm's native 7 joints (no virtual joints needed).
3.  **Sim-to-Real**: Publishes 14-DOF joint commands (plus grippers) via ZMQ.

Usage:
    python vr_openarm_dual_independent.py --robot openarm_dual.yml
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
import copy

try:
    import isaacsim
except ImportError:
    pass

from omni.isaac.kit import SimulationApp

# Parse Arguments
parser = argparse.ArgumentParser()
parser.add_argument("--headless_mode", type=str, default=None)
parser.add_argument("--robot", type=str, default="openarm_dual.yml")
parser.add_argument("--external_robot_configs_path", type=str, default=None)
args = parser.parse_args()

# Start Simulation App
simulation_app = SimulationApp({"headless": args.headless_mode is not None, "width": "1920", "height": "1080"})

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
#  DiffIK Controller (Generic 7-DOF)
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
    print("  VR Dual-Arm OpenArm 7-DOF Teleoperation")
    print("  Right Trigger -> Arm1 (Right) Gripper") # Assuming standard VR mapping
    print("  Left Trigger  -> Arm2 (Left) Gripper")
    print("="*70)
    
    # 1. World Setup
    my_world = World(stage_units_in_meters=1.0)
    my_world.scene.add_default_ground_plane()
    tensor_args = TensorDeviceType()

    # 2. Load Robot Config
    def safe_join(p1, p2):
        if isinstance(p2, dict): raise ValueError("Bad path")
        return os.path.normpath(os.path.join(p1, p2))
    
    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    # Default to openarm_dual.yml
    cfg_raw = load_yaml(safe_join(robot_cfg_path, args.robot))
    robot_cfg = cfg_raw.get("robot_cfg", cfg_raw)
    
    # Joint Names setup for OpenArm
    # Left Arm: 7 Joints + Gripper
    arm_left_joints = [f'openarm_left_joint{i}' for i in range(1, 8)] # 1..7 (7 joints)
    arm_left_gripper = ['openarm_left_finger_joint1', 'openarm_left_finger_joint2'] # Prismatic
    
    # Right Arm: 7 Joints + Gripper
    arm_right_joints = [f'openarm_right_joint{i}' for i in range(1, 8)] # 1..7
    arm_right_gripper = ['openarm_right_finger_joint1', 'openarm_right_finger_joint2']
    
    # Full Control List (for Isaac Sim set_joint_positions)
    # Note: openarm_dual.yml usually defines cspace with the 14 arm joints.
    # Isaac Sim Articulation needs ALL joints if we want to set them all.
    full_control_joints = arm_left_joints + arm_left_gripper + arm_right_joints + arm_right_gripper
    
    # Setup Robot in Isaac Sim
    robot_cfg_scene = copy.deepcopy(robot_cfg)
    # Ensure no locks prevent movement
    if "lock_joints" in robot_cfg_scene.get("kinematics", {}):
        robot_cfg_scene["kinematics"]["lock_joints"] = {}
    
    # Note: we don't force 'joint_names' here, we let add_robot_to_scene handle it
    # But we might need to ensure the URDF is loaded correctly.
    
    from helper import add_robot_to_scene, add_extensions
    add_extensions(simulation_app, args.headless_mode)
    robot, robot_prim_path = add_robot_to_scene(robot_cfg_scene, my_world)
    
    print(f"✅ Robot loaded: {robot_prim_path}")
    
    # 3. Create CudaRobotModel for Kinematics (FK)
    # We use the SAME config (openarm_dual.yml) which defines a 14-DOF cspace.
    kin_cfg = CudaRobotModelConfig.from_data_dict(robot_cfg, tensor_args)
    kin = CudaRobotModel(kin_cfg)
    
    # Identify Link Names for EE
    ee_link_left = "openarm_left_hand_tcp"
    ee_link_right = "openarm_right_hand_tcp"
    
    def to_numpy(t):
        if hasattr(t, "cpu"): return t.cpu().numpy()
        return t

    # Helper: "Full" Zero vector for the 14-DOF model
    # The model expects [left_1..7, right_1..7] usually, based on 'cspace.joint_names' order in YAML
    # Let's Verify the order from the loaded config:
    joint_names_kin = kin.joint_names
    print(f"ℹ️ Kinematics Joint Order: {joint_names_kin}")
    # Likely: [openarm_left_joint1...7, openarm_right_joint1...7]
    
    def fk_arm_left(q_7):
        """FK for Left Arm (7-DOF). Other arm joints set to 0."""
        # Construct full 14-DOF vector
        # Assuming first 7 are left, next 7 are right
        full_q = np.zeros(14, dtype=np.float32)
        full_q[:7] = q_7
        
        q_t = tensor_args.to_device(full_q)
        if q_t.dim() == 1: q_t = q_t.unsqueeze(0)
        
        # We need to map these values to the model's expected order
        # Since we constructed full_q assuming the order matches 'cspace' in YAML, and 'cspace' matches the model...
        # We can just pass it if the order is correct.
        # Ideally we use JointState to be safe, but for speed in a loop, direct mapping is better if we know order.
        # openarm_dual.yml lists: left_1..7 then right_1..7.
        
        res = kin.get_state(q_t)
        # Get EE pose
        # link_names in YAML: ["openarm_left_hand_tcp", "openarm_right_hand_tcp"]
        # res.link_poses includes all links? Or just monitored ones?
        # kin.get_state returns state for ALL links typically or EE?
        # CudaRobotModel default retrieves ee_link if defined, or we can look up by name.
        
        # We can look up specific link index
        if ee_link_left in kin.link_names:
            idx = kin.link_names.index(ee_link_left)
        else:
             # Fallback or debug
             print(f"⚠️ Link {ee_link_left} not found in model. Available: {kin.link_names}")
             idx = 0
        p = res.links_position[:, idx, :].cpu().numpy().flatten()
        q = res.links_quaternion[:, idx, :].cpu().numpy().flatten() # wxyz
        return p, q

    def fk_arm_right(q_7):
        """FK for Right Arm (7-DOF). Other arm joints set to 0."""
        full_q = np.zeros(14, dtype=np.float32)
        full_q[7:] = q_7 # Right arm is usually second 7
        
        q_t = tensor_args.to_device(full_q)
        if q_t.dim() == 1: q_t = q_t.unsqueeze(0)
        
        res = kin.get_state(q_t)
        if ee_link_right in kin.link_names:
            idx = kin.link_names.index(ee_link_right)
        else:
            idx = 0
        p = res.links_position[:, idx, :].cpu().numpy().flatten()
        q = res.links_quaternion[:, idx, :].cpu().numpy().flatten() # wxyz
        return p, q

    # Joint Limits (Approximate from URDF/YAML)
    # OpenArm limits usually -pi to pi or wider.
    # From URDF:
    # J1: -3.49, 1.39 (Left) / -1.39, 3.49 (Right)
    # J2: -3.31, 0.17 (Left) / -0.17, 3.31 (Right)
    # J3: +/- 1.57
    # J4: 0, 2.44
    # J5: +/- 1.57
    # J6: +/- 0.78
    # J7: +/- 1.57
    
    # We can create specific limits for Left and Right.
    limits_left_lower = np.array([-3.49, -3.31, -1.57, 0.0, -1.57, -0.78, -1.57])
    limits_left_upper = np.array([1.39, 0.17, 1.57, 2.44, 1.57, 0.78, 1.57])
    
    limits_right_lower = np.array([-1.39, -0.17, -1.57, 0.0, -1.57, -0.78, -1.57])
    limits_right_upper = np.array([3.49, 3.31, 1.57, 2.44, 1.57, 0.78, 1.57])

    ik_left = DiffIKController(7, limits=(limits_left_lower, limits_left_upper))
    ik_right = DiffIKController(7, limits=(limits_right_lower, limits_right_upper))
    
    # Visualization Targets
    t_left = cuboid.VisualCuboid("/World/target_left", position=np.array([0.4, 0.2, 0.4]), size=0.04, color=np.array([1, 0, 0]))
    t_right = cuboid.VisualCuboid("/World/target_right", position=np.array([0.4, -0.2, 0.4]), size=0.04, color=np.array([0, 0, 1]))
    
    # VR to World Frame mapping
    map_matrix = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]])
    ws = SimpleWebSocketServer()
    
    # --- Home Configuration ---
    # Define a comfortable "Ready" pose
    home_q_left = np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0]) # Elbow up/forward
    home_q_right = np.array([0.0, 0.0, 0.0, 1.5, 0.0, 0.0, 0.0])
    
    grip_left = 0.044 # Open
    grip_right = 0.044 # Open
    
    # State
    q_left = home_q_left.copy()
    q_right = home_q_right.copy()
    
    active = False
    real_active = False
    prev_x = False
    
    # Reference Anchors
    ref_vr = {'left': {'pos': None, 'rot': None}, 'right': {'pos': None, 'rot': None}}
    ref_ee = {'left': {'pos': None, 'rot': None}, 'right': {'pos': None, 'rot': None}}
    
    # Initialize ref_ee using current FK
    p0_l, q0_l = fk_arm_left(q_left)
    ref_ee['left']['pos'] = p0_l
    ref_ee['left']['rot'] = R.from_quat([q0_l[1], q0_l[2], q0_l[3], q0_l[0]]) # wxyz->xyzw
    
    p0_r, q0_r = fk_arm_right(q_right)
    ref_ee['right']['pos'] = p0_r
    ref_ee['right']['rot'] = R.from_quat([q0_r[1], q0_r[2], q0_r[3], q0_r[0]])
    
    # ZMQ Publisher
    import zmq
    context = zmq.Context()
    socket_pub = context.socket(zmq.PUB)
    try:
        socket_pub.bind("tcp://*:5555")
        print("📡 ZMQ Publisher started on port 5555")
    except Exception as e:
        print(f"⚠️ ZMQ Bind Failed: {e}")
        
    print("🚀 Ready. Press A to Reset/Start.")
    my_world.play()
    
    step = 0
    J_left, J_right = None, None
    
    while simulation_app.is_running():
        my_world.step(render=True)
        if not my_world.is_playing(): continue
        
        step += 1
        
        # Initial Set
        if step < 10:
            if step == 1: robot._articulation_view.initialize()
            
            # Set Home Poses for Visualization
            full_sim_q = np.concatenate([
                q_left, [grip_left, grip_left], # Left Arm + 2 Gripper joints
                q_right, [grip_right, grip_right] # Right Arm + 2 Gripper joints
            ])
            # Note: The 'full_control_joints' list must match this order.
            # My list: arm_left(7) + arm_left_grip(2) + arm_right(7) + arm_right_grip(2). Correct.
            idx = [robot.get_dof_index(n) for n in full_control_joints]
            robot.set_joint_positions(full_sim_q, idx)
            continue
            
        # VR Input
        vr_L, vr_R, btns = ws.get_data()
        
        # If not active, keep targets at home
        if not active:
             t_left.set_world_pose(ref_ee['left']['pos'],  [q0_l[0], q0_l[1], q0_l[2], q0_l[3]])
             t_right.set_world_pose(ref_ee['right']['pos'], [q0_r[0], q0_r[1], q0_r[2], q0_r[3]])

        # Grippers (Triggers)
        trig_L = 0.0
        trig_R = 0.0
        for k, v in btns.items():
            if 'trig' in k.lower():
                val = v[0] if isinstance(v, (list, np.ndarray)) else v
                if 'left' in k.lower(): trig_L = float(val)
                if 'right' in k.lower(): trig_R = float(val)
        
        # Map trigger to gripper position (0.044 = Open, 0.0 = Closed)
        grip_left = 0.044 * (1.0 - trig_L)
        grip_right = 0.044 * (1.0 - trig_R)
        
        # Reset (B)
        if btns.get('B'):
            print("🔴 RESET")
            active = False
            q_left = home_q_left.copy()
            q_right = home_q_right.copy()
            # Reset ref_ee to home
            p0_l, q0_l = fk_arm_left(q_left)
            ref_ee['left']['pos'] = p0_l
            ref_ee['left']['rot'] = R.from_quat([q0_l[1], q0_l[2], q0_l[3], q0_l[0]])
            p0_r, q0_r = fk_arm_right(q_right)
            ref_ee['right']['pos'] = p0_r
            ref_ee['right']['rot'] = R.from_quat([q0_r[1], q0_r[2], q0_r[3], q0_r[0]])
            continue
            
        # Start (A)
        if btns.get('A') and not active:
            active = True
            print("🟢 Active - Anchoring VR")
            if vr_L is not None:
                ref_vr['left'] = {'pos': vr_L[:3, 3].copy(), 'rot': R.from_matrix(vr_L[:3, :3])}
            if vr_R is not None:
                ref_vr['right'] = {'pos': vr_R[:3, 3].copy(), 'rot': R.from_matrix(vr_R[:3, :3])}
            J_left, J_right = None, None

        # Toggle Real (X)
        if btns.get('X') and not prev_x:
            real_active = not real_active
            print(f"Real Robot: {'ON' if real_active else 'OFF'}")
        prev_x = btns.get('X', False)
        
        if active:
            # --- Solve IK Left ---
            if vr_L is not None and ref_vr['left']['pos'] is not None:
                # Delta VR
                d_pos = (vr_L[:3, 3] - ref_vr['left']['pos']) * 1.0
                T_world_target = np.eye(4)
                T_world_target[:3, 3] = ref_ee['left']['pos'] + (map_matrix @ d_pos)
                
                # Delta Rot
                d_rot = R.from_matrix(vr_L[:3, :3]) * ref_vr['left']['rot'].inv()
                rot_vec = map_matrix @ d_rot.as_rotvec()
                r_target = R.from_rotvec(rot_vec) * ref_ee['left']['rot']
                T_world_target[:3, :3] = r_target.as_matrix()
                
                # Update Viz
                q_wxyz = r_target.as_quat()[[3, 0, 1, 2]]
                t_left.set_world_pose(T_world_target[:3, 3], q_wxyz)
                
                # Solve
                p_curr, q_curr_wxyz = fk_arm_left(q_left)
                if J_left is None or step % 5 == 0:
                    J_left = ik_left.compute_jacobian(fk_arm_left, q_left)
                
                err = ik_left.compute_pose_error(p_curr, q_curr_wxyz, T_world_target[:3, 3], q_wxyz)
                q_left = ik_left.solve(J_left, err, q_left)

            # --- Solve IK Right ---
            if vr_R is not None and ref_vr['right']['pos'] is not None:
                d_pos = (vr_R[:3, 3] - ref_vr['right']['pos']) * 1.0
                T_world_target = np.eye(4)
                T_world_target[:3, 3] = ref_ee['right']['pos'] + (map_matrix @ d_pos)
                
                d_rot = R.from_matrix(vr_R[:3, :3]) * ref_vr['right']['rot'].inv()
                rot_vec = map_matrix @ d_rot.as_rotvec()
                r_target = R.from_rotvec(rot_vec) * ref_ee['right']['rot']
                q_wxyz = r_target.as_quat()[[3, 0, 1, 2]]
                t_right.set_world_pose(T_world_target[:3, 3], q_wxyz)
                
                p_curr, q_curr_wxyz = fk_arm_right(q_right)
                if J_right is None or step % 5 == 0:
                    J_right = ik_right.compute_jacobian(fk_arm_right, q_right)
                
                err = ik_right.compute_pose_error(p_curr, q_curr_wxyz, T_world_target[:3, 3], q_wxyz)
                q_right = ik_right.solve(J_right, err, q_right)

        # Apply to Simulation
        full_sim_q = np.concatenate([
            q_left, [grip_left, grip_left],
            q_right, [grip_right, grip_right]
        ])
        idx = [robot.get_dof_index(n) for n in full_control_joints]
        robot.set_joint_positions(full_sim_q, idx)
        
        # Publish ZMQ
        # Packet: [Left_1..7, GripL, Right_1..7, GripR] (16 floats)
        # Note: Previous script sent 14 floats (6+1 per arm).
        # We will send 16 (7+1 per arm) because OpenArm is 7-DOF.
        # User's receiver script should adapt to 16 floats or we can discuss if they need 14.
        # Assuming we send everything.
        zmqa_ction = np.concatenate([q_left, [grip_left], q_right, [grip_right]])
        
        if socket_pub:
            socket_pub.send_json({
                "action": zmqa_ction.tolist(),
                "real_active": real_active,
                "time": time.time()
            })

    simulation_app.close()

if __name__ == "__main__":
    main()
