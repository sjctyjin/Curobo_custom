#!/usr/bin/env python3
"""
Dual-Arm VR DiffIK Teleoperation
For Robot: dual_piper_with_body.yml (12 DOF)
Maps VR Left Controller -> Arm 1
Maps VR Right Controller -> Arm 2
"""

import argparse
import sys
import os
import time
import json
import threading
import socket
import numpy as np
import torch
from scipy.spatial.transform import Rotation as R

try:
    import isaacsim
except ImportError:
    pass

from omni.isaac.kit import SimulationApp

# 解析參數
parser = argparse.ArgumentParser()
parser.add_argument("--headless_mode", type=str, default=None)
parser.add_argument("--robot", type=str, default="dual_piper_with_body.yml")
parser.add_argument("--external_robot_configs_path", type=str, default=None)
args = parser.parse_args()

# 啟動 Simulation App
simulation_app = SimulationApp({"headless": args.headless_mode is not None, "width": "1920", "height": "1080"})

from omni.isaac.core import World
from omni.isaac.core.objects import cuboid
from omni.isaac.core.utils.types import ArticulationAction
from curobo.util.usd_helper import UsdHelper
from curobo.util_file import get_robot_configs_path, get_world_configs_path, join_path, load_yaml
from curobo.types.base import TensorDeviceType
from curobo.types.robot import JointState as RobotJointState
from curobo.types.state import JointState
from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig
from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel, CudaRobotModelConfig

# =================================================================================
#  WebSocket Server with Left/Right Support
# =================================================================================
class SimpleWebSocketServer:
    def __init__(self, port=8765):
        self.port = port
        self.latest_data = {"l": None, "r": None, "buttons": {}, "head": None}
        self.running = True
        self.message_to_send = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()
        print(f"🌐 Dual-Hand WebSocket Server on port {port}")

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
                    # Basic WebSocket Frame Parsing
                    h = client.recv(2)
                    if len(h) < 2: break
                    plen = h[1] & 0x7F
                    if plen == 126:
                        b = client.recv(2)
                        plen = int.from_bytes(b, 'big')
                    elif plen == 127:
                        b = client.recv(8)
                        plen = int.from_bytes(b, 'big')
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
                        
                        # Parsing Left/Right Controllers
                        if msg.get('l'):
                            self.latest_data['l'] = np.array(msg['l']).reshape((4, 4), order='F')
                        if msg.get('r'):
                            self.latest_data['r'] = np.array(msg['r']).reshape((4, 4), order='F')
                        if msg.get('buttons'):
                            self.latest_data['buttons'] = msg['buttons']
                        if 'head' in msg:
                            self.latest_data['head'] = np.array(msg['head']).reshape((4, 4), order='F')
                            
                except BlockingIOError:
                    pass
                except Exception:
                    break
                
                # Send (HUD)
                if self.message_to_send:
                    try:
                        msg = json.dumps(self.message_to_send).encode('utf-8')
                        header = bytearray([0x81])
                        if len(msg) < 126: header.append(len(msg))
                        elif len(msg) < 65536:
                            header.append(126)
                            header.extend(len(msg).to_bytes(2, 'big'))
                        else:
                            header.append(127)
                            header.extend(len(msg).to_bytes(8, 'big'))
                        client.send(header + msg)
                        self.message_to_send = None
                    except: pass
                
                time.sleep(0.001)
                
        except Exception as e:
            print(f"Client Error: {e}")

    def get_data(self):
        return self.latest_data['l'], self.latest_data['r'], self.latest_data['buttons'], self.latest_data['head']
    
    def set_hud_data(self, data):
        self.message_to_send = data

# =================================================================================
#  DiffIK Controller
# =================================================================================
class DiffIKController:
    def __init__(self, num_joints, device="cuda:0"):
        self.num_joints = num_joints
        self.device = device
        self.damping = 0.05
        self.position_gain = 1.0
        self.orientation_gain = 1.0
        self.max_delta_q = 0.05
        self.eps = 1e-4

    def compute_pose_error(self, curr_pos, curr_quat, tgt_pos, tgt_quat):
        pos_err = (tgt_pos - curr_pos) * self.position_gain
        r_curr = R.from_quat([curr_quat[1], curr_quat[2], curr_quat[3], curr_quat[0]])
        r_tgt = R.from_quat([tgt_quat[1], tgt_quat[2], tgt_quat[3], tgt_quat[0]])
        rot_vec = (r_tgt * r_curr.inv()).as_rotvec() * self.orientation_gain
        return np.concatenate([pos_err.flatten(), rot_vec])

    def compute_jacobian(self, fk_func, q):
        J = np.zeros((6, self.num_joints))
        p0, q0 = fk_func(q)
        r0 = R.from_quat([q0[1], q0[2], q0[3], q0[0]])
        
        for i in range(self.num_joints):
            q_p = q.copy(); q_p[i] += self.eps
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
        return q_curr + dq

# =================================================================================
#  Main
# =================================================================================
def main():
    import copy
    
    # 1. Helper function for safe path joining
    def safe_join(p1, p2):
        if isinstance(p2, dict): raise ValueError("Bad path dict")
        return os.path.normpath(os.path.join(p1, p2))

    # 2. World Setup
    my_world = World(stage_units_in_meters=1.0)
    my_world.scene.add_default_ground_plane()
    tensor_args = TensorDeviceType()

    # 3. Load Base Robot Config
    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    cfg_raw = load_yaml(safe_join(robot_cfg_path, args.robot))
    robot_cfg_base = cfg_raw.get("robot_cfg", cfg_raw)

    # Joint names
    arm1_joints = ['arm1_joint1','arm1_joint2', 'arm1_joint3','arm1_joint4' ,'arm1_joint5', 'arm1_joint6']
    arm2_joints = ['arm2_joint1','arm2_joint2', 'arm2_joint3','arm2_joint4' ,'arm2_joint5', 'arm2_joint6']
    full_joints = arm1_joints + arm2_joints

    # ====== Create TWO SEPARATE Kinematics Configs ======
    # Config for Arm1: ee_link = arm1_gripper_point, cspace = arm1 joints only
    robot_cfg_arm1 = copy.deepcopy(robot_cfg_base)
    robot_cfg_arm1["kinematics"]["ee_link"] = "arm1_gripper_point"
    robot_cfg_arm1["kinematics"]["link_names"] = None  # Not needed for single EE
    # Lock arm2 joints so only arm1 is in cspace
    robot_cfg_arm1["kinematics"]["lock_joints"] = {j: 0.0 for j in arm2_joints}
    robot_cfg_arm1["kinematics"]["cspace"]["joint_names"] = arm1_joints
    robot_cfg_arm1["kinematics"]["cspace"]["retract_config"] = [0.0] * 6
    robot_cfg_arm1["kinematics"]["cspace"]["null_space_weight"] = [1.0] * 6
    robot_cfg_arm1["kinematics"]["cspace"]["cspace_distance_weight"] = [1.0] * 6
    
    # Config for Arm2: ee_link = arm2_gripper_point, cspace = arm2 joints only
    robot_cfg_arm2 = copy.deepcopy(robot_cfg_base)
    robot_cfg_arm2["kinematics"]["ee_link"] = "arm2_gripper_point"
    robot_cfg_arm2["kinematics"]["link_names"] = None
    # Lock arm1 joints so only arm2 is in cspace
    robot_cfg_arm2["kinematics"]["lock_joints"] = {j: 0.0 for j in arm1_joints}
    robot_cfg_arm2["kinematics"]["cspace"]["joint_names"] = arm2_joints
    robot_cfg_arm2["kinematics"]["cspace"]["retract_config"] = [0.0] * 6
    robot_cfg_arm2["kinematics"]["cspace"]["null_space_weight"] = [1.0] * 6
    robot_cfg_arm2["kinematics"]["cspace"]["cspace_distance_weight"] = [1.0] * 6
    
    print("✅ Created separate kinematics configs for Arm1 and Arm2")

    # ====== Load Robot into Scene (with full 12 DOF for simulation) ======
    from helper import add_robot_to_scene, add_extensions
    add_extensions(simulation_app, args.headless_mode)
    
    # For scene loading, we need the original config with all joints
    robot_cfg_scene = copy.deepcopy(robot_cfg_base)
    if "lock_joints" in robot_cfg_scene["kinematics"]:
        robot_cfg_scene["kinematics"]["lock_joints"] = {}
    robot_cfg_scene["kinematics"]["cspace"]["joint_names"] = full_joints
    robot_cfg_scene["kinematics"]["cspace"]["retract_config"] = [0.0] * 12
    robot_cfg_scene["kinematics"]["cspace"]["null_space_weight"] = [1.0] * 12
    robot_cfg_scene["kinematics"]["cspace"]["cspace_distance_weight"] = [1.0] * 12
    
    robot, robot_prim_path = add_robot_to_scene(robot_cfg_scene, my_world)
    articulation_controller = robot.get_articulation_controller()
    
    # ====== Init TWO Kinematics Models ======
    print("Initializing Arm1 Kinematics (ee_link=arm1_gripper_point)...")
    kin_config_arm1 = CudaRobotModelConfig.from_data_dict(robot_cfg_arm1, tensor_args)
    kinematics_arm1 = CudaRobotModel(kin_config_arm1)
    
    print("Initializing Arm2 Kinematics (ee_link=arm2_gripper_point)...")
    kin_config_arm2 = CudaRobotModelConfig.from_data_dict(robot_cfg_arm2, tensor_args)
    kinematics_arm2 = CudaRobotModel(kin_config_arm2)
    
    print("✅ Both kinematics models initialized successfully!")
    
    # 4. Controllers (Independent for Left and Right Arms)
    ik_left = DiffIKController(6)
    ik_right = DiffIKController(6)
    
    # 5. Visual Markers
    t_left = cuboid.VisualCuboid("/World/target_L", position=np.array([0,0.3,0.5]), size=0.04, color=np.array([1,0,0]))
    t_right = cuboid.VisualCuboid("/World/target_R", position=np.array([0,-0.3,0.5]), size=0.04, color=np.array([0,0,1]))
    
    # 6. Mappings
    # VR -> Robot: X_r = -Z_v, Y_r = -X_v, Z_r = Y_v
    map_matrix_arm2 = np.array([[0,0,-1], [-1,0,0], [0,1,0]])
    
    # Arm1 has 180° X rotation (rpy="3.14 0 0"), which flips Y and Z
    # So for arm1: Y -> -Y, Z -> -Z
    # Combined mapping: X_r = -Z_v, Y_r = X_v, Z_r = -Y_v
    map_matrix_arm1 = np.array([[0,0,-1], [1,0,0], [0,-1,0]])
    
    ws = SimpleWebSocketServer()
    active = False
    debug_counter = 0
    
    # Reference States
    ref_vr = {'l': {'pos':None, 'rot':None}, 'r': {'pos':None, 'rot':None}}
    ref_ee = {'l': {'pos':None, 'rot':None}, 'r': {'pos':None, 'rot':None}}
    
    # ====== FK Functions using SEPARATE Kinematics ======
    def fk_arm1(q_6):
        """FK for Arm1 only (6 DOF)"""
        q_t = tensor_args.to_device(q_6)
        if q_t.dim()==1: q_t = q_t.unsqueeze(0)
        js = JointState(position=q_t, joint_names=arm1_joints).get_ordered_joint_state(kinematics_arm1.joint_names)
        res = kinematics_arm1.get_state(js.position)
        p = res.ee_position.cpu().numpy().flatten()
        q = res.ee_quaternion.cpu().numpy().flatten()  # wxyz
        return p, q

    def fk_arm2(q_6):
        """FK for Arm2 only (6 DOF)"""
        q_t = tensor_args.to_device(q_6)
        if q_t.dim()==1: q_t = q_t.unsqueeze(0)
        js = JointState(position=q_t, joint_names=arm2_joints).get_ordered_joint_state(kinematics_arm2.joint_names)
        res = kinematics_arm2.get_state(js.position)
        p = res.ee_position.cpu().numpy().flatten()
        q = res.ee_quaternion.cpu().numpy().flatten()  # wxyz
        return p, q

    # Jacobian Cache
    J_L, J_R = None, None
    step = 0
    
    print("🚀 Dual-Arm Teleop Ready (Independent IK). Press A to Reset/Start.")
    print("📌 Note: Arm1 has 180° X rotation - using flipped mapping matrix")
    my_world.play()
    
    while simulation_app.is_running():
        my_world.step(render=True)
        if not my_world.is_playing(): continue
        step += 1
        if step < 20: 
            if step==1: robot._articulation_view.initialize()
            robot.set_joint_positions([0.0]*12, [robot.get_dof_index(n) for n in full_joints])
            continue

        # Get Current (using separate FK for each arm)
        full_q = robot.get_joints_state().positions[:12].copy()
        q_L, q_R = full_q[:6].copy(), full_q[6:].copy()
        p_L, r_L = fk_arm1(q_L)
        p_R, r_R = fk_arm2(q_R)

        # VR Input
        vr_L, vr_R, btns, _ = ws.get_data()
        
        # Reset Logic (A Button)
        if btns.get('A'):
            if not active: # Activate on first press
                active = True
                print("🟢 Active")
                
            # Update References
            if vr_L is not None:
                ref_vr['l']['pos'] = vr_L[:3, 3].copy()
                ref_vr['l']['rot'] = R.from_matrix(vr_L[:3, :3])
                ref_ee['l']['pos'] = p_L.copy()
                ref_ee['l']['rot'] = R.from_quat([r_L[1], r_L[2], r_L[3], r_L[0]])
                J_L = None # Reset Jacobian
                
            if vr_R is not None:
                ref_vr['r']['pos'] = vr_R[:3, 3].copy()
                ref_vr['r']['rot'] = R.from_matrix(vr_R[:3, :3])
                ref_ee['r']['pos'] = p_R.copy()
                ref_ee['r']['rot'] = R.from_quat([r_R[1], r_R[2], r_R[3], r_R[0]])
                J_R = None
            print("🏠 Reset References")
            
        # Control Loop
        if active:
            debug_counter += 1
            
            # --- Left Arm Control (Arm1) - uses map_matrix_arm1 ---
            if vr_L is not None and ref_vr['l']['pos'] is not None:
                # Position Delta (using arm1's flipped mapping)
                d_pos_g = (vr_L[:3,3] - ref_vr['l']['pos']) * 1.5
                d_pos_r = map_matrix_arm1 @ d_pos_g
                tgt_p_L = ref_ee['l']['pos'] + d_pos_r
                
                # Rotation Delta
                curr_vr_rot = R.from_matrix(vr_L[:3,:3])
                d_rot_g = curr_vr_rot * ref_vr['l']['rot'].inv()
                rot_vec = map_matrix_arm1 @ d_rot_g.as_rotvec()
                tgt_r_L = R.from_rotvec(rot_vec) * ref_ee['l']['rot']
                tgt_q_L_xyzw = tgt_r_L.as_quat()
                tgt_q_L_wxyz = np.array([tgt_q_L_xyzw[3], tgt_q_L_xyzw[0], tgt_q_L_xyzw[1], tgt_q_L_xyzw[2]])
                
                t_left.set_world_pose(tgt_p_L, tgt_q_L_xyzw)
                
                # DiffIK for Arm1
                if J_L is None or step%3==0: J_L = ik_left.compute_jacobian(fk_arm1, q_L)
                err = ik_left.compute_pose_error(p_L, r_L, tgt_p_L, tgt_q_L_wxyz)
                q_L = ik_left.solve(J_L, err, q_L)
                
                # Debug output every 60 frames
                if debug_counter % 60 == 0:
                    print(f"[Arm1] curr_p={p_L[:3]}, tgt_p={tgt_p_L[:3]}, err_norm={np.linalg.norm(err[:3]):.4f}")

            # --- Right Arm Control (Arm2) - uses map_matrix_arm2 ---
            if vr_R is not None and ref_vr['r']['pos'] is not None:
                # Position Delta
                d_pos_g = (vr_R[:3,3] - ref_vr['r']['pos']) * 1.5
                d_pos_r = map_matrix_arm2 @ d_pos_g
                tgt_p_R = ref_ee['r']['pos'] + d_pos_r
                
                # Rotation Delta
                curr_vr_rot = R.from_matrix(vr_R[:3,:3])
                d_rot_g = curr_vr_rot * ref_vr['r']['rot'].inv()
                rot_vec = map_matrix_arm2 @ d_rot_g.as_rotvec()
                tgt_r_R = R.from_rotvec(rot_vec) * ref_ee['r']['rot']
                tgt_q_R_xyzw = tgt_r_R.as_quat()
                tgt_q_R_wxyz = np.array([tgt_q_R_xyzw[3], tgt_q_R_xyzw[0], tgt_q_R_xyzw[1], tgt_q_R_xyzw[2]])
                
                t_right.set_world_pose(tgt_p_R, tgt_q_R_xyzw)
                
                # DiffIK for Arm2
                if J_R is None or step%3==0: J_R = ik_right.compute_jacobian(fk_arm2, q_R)
                err = ik_right.compute_pose_error(p_R, r_R, tgt_p_R, tgt_q_R_wxyz)
                q_R = ik_right.solve(J_R, err, q_R)
                
                # Debug output every 60 frames
                if debug_counter % 60 == 0:
                    print(f"[Arm2] curr_p={p_R[:3]}, tgt_p={tgt_p_R[:3]}, err_norm={np.linalg.norm(err[:3]):.4f}")

            # Apply Combined
            full_q_target = np.concatenate([q_L, q_R])
            robot.set_joint_positions(full_q_target, [robot.get_dof_index(n) for n in full_joints])

    simulation_app.close()

if __name__ == "__main__":
    main()
