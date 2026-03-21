#!/usr/bin/env python3
"""
VR Dual-Arm Piper Teleoperation (Upright Arms on Car)
=====================================================
Uses TWO INDEPENDENT single-arm IK solvers (CuRobo) for UPRIGHT mounted
Piper arms on a mobile car platform.

Key Differences from vr_piper_dual_independent.py:
  - Arms are mounted UPRIGHT (rpy="0 0 0") instead of inverted (rpy="3.14 0 0")
  - Frame transforms use identity rotation (no 180° flip)
  - Adjusted VR mapping matrix for upright orientation
  - Widened joint1 limits to match URDF (-2.618 to 2.618)

Key Logic:
1. Get VR Target in World Frame.
2. Transform World Target -> Local Arm Frame (Upright).
3. Solve IK in Local Frame (using standard piper.yml).
4. **Gripper Control**: Maps Trigger (0-1) to Joint 7 (0 to -0.09).
5. Output: 14-DOF Joint State (6 IK + 1 Gripper per arm).

Usage:
    python vr_piper_dual_independent_up.py --robot dual_piper_car_up.yml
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
parser.add_argument("--robot", type=str, default="dual_piper_car_side.yml")
parser.add_argument("--external_robot_configs_path", type=str, default=None)
parser.add_argument("--ubuntu_ip", type=str, default="192.168.1.125", help="IP of Ubuntu Robot PC for vehicle telemetry")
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
        self.client = None  # Store client reference for sending HUD data back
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
                self.client = client  # Save for HUD sending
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
            
            self.client = None  # Client disconnected
                
        except Exception as e:
            self.client = None
            print(f"Client Error: {e}")

    def send_hud(self, hud_data):
        """Send HUD data back to the VR client via WebSocket"""
        if self.client is None:
            return
        try:
            payload = json.dumps({"hud": hud_data}).encode()
            # Build WebSocket frame (server → client, no mask)
            frame = bytearray()
            frame.append(0x81)  # FIN + Text opcode
            length = len(payload)
            if length < 126:
                frame.append(length)
            elif length < 65536:
                frame.append(126)
                frame.extend(length.to_bytes(2, 'big'))
            else:
                frame.append(127)
                frame.extend(length.to_bytes(8, 'big'))
            frame.extend(payload)
            self.client.sendall(bytes(frame))
        except Exception:
            pass  # Silently ignore send errors

    def get_data(self):
        return self.latest_data['l'], self.latest_data['r'], self.latest_data['buttons']


# =================================================================================
#  DiffIK Controller
# =================================================================================
class DiffIKController:
    def __init__(self, num_joints=6, limits=None):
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
    print("  VR Dual-Arm Piper Teleoperation (Upright, 14-DOF)")
    print("  Right Trigger -> Arm2 (Right) Gripper")
    print("  Left Trigger  -> Arm1 (Left) Gripper")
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
    
    # Define 14 Arm Joints (7 per arm) + 4 Wheel Joints
    # Note: joint7 is the gripper (0 to -0.09)
    arm1_joints = [f'arm1_joint{i}' for i in range(1, 8)] # 1..7
    arm2_joints = [f'arm2_joint{i}' for i in range(1, 8)] # 1..7
    wheel_joints = ['front_right_wheel', 'front_left_wheel', 'rear_left_wheel', 'rear_right_wheel']
    full_joints = arm1_joints + arm2_joints + wheel_joints
    
    robot_cfg_scene = copy.deepcopy(robot_cfg)
    if "lock_joints" in robot_cfg_scene.get("kinematics", {}):
        robot_cfg_scene["kinematics"]["lock_joints"] = {}
    robot_cfg_scene["kinematics"]["cspace"]["joint_names"] = full_joints
    
    # Update retract/weights to 18 (14 arm + 4 wheel)
    n_joints = len(full_joints)  # 18
    robot_cfg_scene["kinematics"]["cspace"]["retract_config"] = [0.0] * n_joints
    robot_cfg_scene["kinematics"]["cspace"]["null_space_weight"] = [1.0] * n_joints
    robot_cfg_scene["kinematics"]["cspace"]["cspace_distance_weight"] = [1.0] * n_joints
    
    from helper import add_robot_to_scene, add_extensions
    add_extensions(simulation_app, args.headless_mode)
    robot, robot_prim_path = add_robot_to_scene(robot_cfg_scene, my_world)
    
    print(f"✅ Dual-arm robot loaded: {robot_prim_path}")
    
    # 3. Create Independent Kinematics (Still 6-DOF per arm for IK)
    piper_cfg_raw = load_yaml(safe_join(robot_cfg_path, "piper.yml"))
    piper_cfg = piper_cfg_raw.get("robot_cfg", piper_cfg_raw)
    single_arm_joints = ['joint1','joint2', 'joint3','joint4' ,'joint5', 'joint6']
    kin_cfg = CudaRobotModelConfig.from_data_dict(piper_cfg, tensor_args)
    kin = CudaRobotModel(kin_cfg)
    
    # Gripper point offset (from URDF)
    GP_OFFSET = np.array([0, 0, 0.0]) 
    
    def to_numpy(t):
        if hasattr(t, "cpu"):
            return t.cpu().numpy()
        return t

    def fk_single_arm(q_6):
        """Pure FK using piper.yml kinematics (Returns Link 6 Pose)"""
        q_t = tensor_args.to_device(q_6)
        if q_t.dim() == 1:
            q_t = q_t.unsqueeze(0)
        js = JointState(position=q_t, joint_names=single_arm_joints).get_ordered_joint_state(kin.joint_names)
        res = kin.get_state(js.position)
        p = to_numpy(res.ee_position).flatten()
        q = to_numpy(res.ee_quaternion).flatten()  # wxyz
        return p, q

    def get_tip_pose(p_l6, q_l6_wxyz):
        """Calculate Tip Pose from Link 6 Pose"""
        r = R.from_quat([q_l6_wxyz[1], q_l6_wxyz[2], q_l6_wxyz[3], q_l6_wxyz[0]])
        p_tip = p_l6 + r.as_matrix() @ GP_OFFSET
        return p_tip, q_l6_wxyz

    def get_l6_from_tip(p_tip_world, q_tip_world):
        """Calculate Link 6 Pose from Desired Tip Pose"""
        r = R.from_quat([q_tip_world[1], q_tip_world[2], q_tip_world[3], q_tip_world[0]])
        p_l6 = p_tip_world - r.as_matrix() @ GP_OFFSET
        return p_l6, q_tip_world

    
    # Joint Limits from URDF (widened joint1 to match URDF, prevents PhysX errors)
    # 1: -2.618, 2.618
    # 2: 0, 3.14
    # 3: -2.967, 0
    # 4: -1.745, 1.745
    # 5: -1.22, 1.22
    # 6: -2.0944, 2.0944
    limits_lower = np.array([-2.618, 0.0, -2.967, -1.745, -1.22, -2.0944])
    limits_upper = np.array([2.618, 3.14, 0.0, 1.745, 1.22, 2.0944])
    
    ik_arm1 = DiffIKController(6, limits=(limits_lower, limits_upper))
    ik_arm2 = DiffIKController(6, limits=(limits_lower, limits_upper))
    
    t_arm1 = cuboid.VisualCuboid("/World/target_arm1", position=np.array([0.4, 0.2, 1.5]), size=0.04, color=np.array([1, 0, 0]))
    t_arm2 = cuboid.VisualCuboid("/World/target_arm2", position=np.array([0.4, -0.2, 1.5]), size=0.04, color=np.array([0, 0, 1]))
    
    # VR Mapping Matrix (VR Headset -> Isaac Sim World Space)
    # VR_X = Right (+), Left (-)
    # VR_Y = Up (+), Down (-)
    # VR_Z = Back (+), Forward (-)
    # 
    # Isaac Sim Robot: X=Forward, Y=Left, Z=Up
    # Target Mapping:
    # VR_X (Right)   -> Isaac -Y (Right)    => [0, -1, 0]
    # VR_Y (Up)      -> Isaac +Z (Up)       => [0, 0, 1]
    # VR_Z (Forward) -> Isaac +X (Forward)  => [-1, 0, 0]
    map_matrix = np.array([
        [-1,  0,  0],   # X_world (Forward) <- VR -Z (Forward) => VR_Z is row 0, col 2 => [0, 0, -1] is wrong format here, it's [col0, col1, col2] for [VR_X, VR_Y, VR_Z].
                        # Actually: row 0 is World X. It gets (VR_Z * -1). So [0, 0, -1].
        [ 0, -1,  0],   # Actually: row 1 is World Y. It gets (VR_X * -1). So [-1, 0, 0].
        [ 0,  0,  1],   # Actually: row 2 is World Z. It gets (VR_Y *  1). So [0, 1, 0].
    ])
    
    # Correct Matrix Shape: (World) = Matrix @ (VR)
    # [World_X]   [  0,  0, -1 ]   [ VR_X ]
    # [World_Y] = [ -1,  0,  0 ] * [ VR_Y ]
    # [World_Z]   [  0,  1,  0 ]   [ VR_Z ]
    map_matrix = np.array([
        [ 0,  0, -1],   # World X (Forward) <- VR -Z
        [-1,  0,  0],   # World Y (Left)    <- VR -X
        [ 0,  1,  0],   # World Z (Up)      <- VR Y
    ])
    
    ws = SimpleWebSocketServer()
    
    # --- Frame Transforms for SIDE arms (側裝 90 度) ---
    # 這裡告訴 IK 求解器：「你的手是真的向側面倒下安裝的！」
    # Arm1 (Left): xyz="0.26 0.105 1.17" rpy="-1.57 1.57 0" (根據 URDF)
    T_world_base1 = np.eye(4)
    T_world_base1[:3, 3] = [0.26, 0.105, 1.17]
    T_world_base1[:3, :3] = R.from_euler('xyz', [-1.57, 1.57, 0]).as_matrix()
    T_base1_world = np.linalg.inv(T_world_base1)
    
    # Arm2 (Right): xyz="0.26 -0.105 1.17" rpy="1.57 1.57 0" (根據 URDF)
    T_world_base2 = np.eye(4)
    T_world_base2[:3, 3] = [0.26, -0.105, 1.17]
    T_world_base2[:3, :3] = R.from_euler('xyz', [1.57, 1.57, 0]).as_matrix()
    T_base2_world = np.linalg.inv(T_world_base2)

    # Home Configurations for SIDE arms
    # 側裝後，J1(第一軸)變成了負責「上下(Pitch)」的關節，J2變成了「左右(Yaw)」。
    # 這裡設定一個預設往前看的合適姿勢
    home_q_arm1 = np.array([-1.0,  2.0, -0.6,  0.26, -1.22  ,  1.7])
    home_grip_arm1 = -0.04
    
    home_q_arm2 = np.array([1.0, 2.0, -0.6, -0.26, -1.22, -1.7])
    home_grip_arm2 = -0.04
    
    wheel_home = [0.0, 0.0, 0.0, 0.0]  # Lock all 4 wheels at 0
    full_home_q = np.concatenate([home_q_arm1, [home_grip_arm1], home_q_arm2, [home_grip_arm2], wheel_home])
    
    # PhysX safety: maximum allowed drive target is ±2π
    MAX_DRIVE_TARGET = 2.0 * np.pi

    # --- Pre-calculate Home World Poses from FK ---
    p_home1_local, q_home1_local = fk_single_arm(home_q_arm1)
    # Convert wxyz -> xyzw for scipy
    q1_xyzw = np.array([q_home1_local[1], q_home1_local[2], q_home1_local[3], q_home1_local[0]])
    T_b_g1 = np.eye(4)
    T_b_g1[:3, 3] = p_home1_local
    T_b_g1[:3, :3] = R.from_quat(q1_xyzw).as_matrix()
    T_w_g1 = T_world_base1 @ T_b_g1
    
    p_home2_local, q_home2_local = fk_single_arm(home_q_arm2)
    q2_xyzw = np.array([q_home2_local[1], q_home2_local[2], q_home2_local[3], q_home2_local[0]])
    T_b_g2 = np.eye(4)
    T_b_g2[:3, 3] = p_home2_local
    T_b_g2[:3, :3] = R.from_quat(q2_xyzw).as_matrix()
    T_w_g2 = T_world_base2 @ T_b_g2

    ref_ee = {
        'arm1': {
            'pos': T_w_g1[:3, 3],
            'rot': R.from_matrix(T_w_g1[:3, :3])
        },
        'arm2': {
            'pos': T_w_g2[:3, 3],
            'rot': R.from_matrix(T_w_g2[:3, :3])
        }
    }

    # Isaac Sim visual markers use wxyz quaternion
    q1_w_xyzw = ref_ee['arm1']['rot'].as_quat()
    q1_w_wxyz = np.array([q1_w_xyzw[3], q1_w_xyzw[0], q1_w_xyzw[1], q1_w_xyzw[2]])
    q2_w_xyzw = ref_ee['arm2']['rot'].as_quat()
    q2_w_wxyz = np.array([q2_w_xyzw[3], q2_w_xyzw[0], q2_w_xyzw[1], q2_w_xyzw[2]])

    print(f"📍 Arm1 Home World Pos: {ref_ee['arm1']['pos']}")
    print(f"📍 Arm2 Home World Pos: {ref_ee['arm2']['pos']}")

    def transform_target_to_local(tgt_pos_w, tgt_quat_w, T_base_world):
        """Transform world pose to arm-local frame"""
        T_world_tgt = np.eye(4)
        T_world_tgt[:3, 3] = tgt_pos_w
        T_world_tgt[:3, :3] = R.from_quat(tgt_quat_w).as_matrix() 
        T_local_tgt = T_base_world @ T_world_tgt
        p_local = T_local_tgt[:3, 3]
        r_local = R.from_matrix(T_local_tgt[:3, :3])
        q_local_xyzw = r_local.as_quat()
        q_local_wxyz = np.array([q_local_xyzw[3], q_local_xyzw[0], q_local_xyzw[1], q_local_xyzw[2]])
        return p_local, q_local_wxyz

    active = False
    ref_vr = {'arm1': {'pos': None, 'rot': None}, 'arm2': {'pos': None, 'rot': None}}
    
    q_arm1 = home_q_arm1.copy()
    q_arm2 = home_q_arm2.copy()
    grip_arm1 = home_grip_arm1
    grip_arm2 = home_grip_arm2
    
    J_arm1, J_arm2 = None, None
    debug_counter = 0
    step = 0

    # --- Piper Real Robot Interface removed (Moved to lerobot_bridge.py on Ubuntu) ---
    real_active = False
    is_recording = False
    prev_x = False
    prev_y = False
    prev_a = False  # Edge detection for A button toggle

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

    # ZMQ SUB: 接收 Ubuntu 端車輛資訊回傳 (port 5556)
    socket_vehicle = context.socket(zmq.SUB)
    socket_vehicle.setsockopt(zmq.CONFLATE, 1)  # 只保留最新一筆
    socket_vehicle.setsockopt_string(zmq.SUBSCRIBE, "")
    try:
        socket_vehicle.connect(f"tcp://{args.ubuntu_ip}:5556")
        print(f"🚗 ZMQ Vehicle Telemetry Subscriber connected to {args.ubuntu_ip}:5556")
    except Exception as e:
        print(f"⚠️ Vehicle Telemetry SUB connect failed: {e}")
    vehicle_info = {}  # 最新車輛狀態快取

    # 底盤速度參數
    MAX_LINEAR_VEL = 0.1   # m/s
    MAX_ANGULAR_VEL = 0.5  # rad/s
    STICK_DEADZONE = 0.15
    base_linear = 0.0
    base_angular = 0.0

    print("🚀 Ready. Press A to Start/Pause/Resume.")
    my_world.play()
    
    while simulation_app.is_running():
        my_world.step(render=True)
        if not my_world.is_playing():
            continue
        
        step += 1
        
        if step < 30:
            if step == 1:
                robot._articulation_view.initialize()
            idx = [robot.get_dof_index(n) for n in full_joints]
            robot.set_joint_positions(np.clip(full_home_q, -MAX_DRIVE_TARGET, MAX_DRIVE_TARGET), idx)
            continue
        
        # Read VR Inputs
        vr_L, vr_R, btns = ws.get_data()

        # Update Visuals when IDLE
        if not active:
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
            idx = np.array([robot.get_dof_index(n) for n in full_joints], dtype=int)
            robot.set_joint_positions(np.clip(full_home_q, -MAX_DRIVE_TARGET, MAX_DRIVE_TARGET), idx)
            # ZMQ: only send 14 arm joints (exclude 4 wheel joints)
            arm_only_home = np.concatenate([home_q_arm1, [home_grip_arm1], home_q_arm2, [home_grip_arm2]])
            socket_pub.send_json({"action": arm_only_home.tolist(), "reset": True, "real_active": real_active, "time": time.time()})
            continue

        # Toggle Real following with X
        if btns.get('X') and not prev_x:
            real_active = not real_active
            print(f"{'🟢' if real_active else '🔴'} Real-World Following Flag: {'ENABLED' if real_active else 'DISABLED'}")
        prev_x = btns.get('X', False)

        # Recording (Y)
        if btns.get('Y') and not prev_y:
            is_recording = not is_recording
            print(f"🎥 Recording: {'ON' if is_recording else 'OFF'}")
        prev_y = btns.get('Y', False)

        # Toggle A: Start / Pause / Resume
        a_pressed = btns.get('A', False)
        if a_pressed and not prev_a:
            if not active:
                # --- ACTIVATE: Start or Resume following ---
                active = True
                # Re-anchor VR reference to current controller positions
                if vr_R is not None:
                    ref_vr['arm2'] = {'pos': vr_R[:3, 3].copy(), 'rot': R.from_matrix(vr_R[:3, :3])}
                if vr_L is not None:
                    ref_vr['arm1'] = {'pos': vr_L[:3, 3].copy(), 'rot': R.from_matrix(vr_L[:3, :3])}
                
                # Re-anchor EE reference to CURRENT arm world poses (not home)
                p1_local, q1_local = fk_single_arm(q_arm1)
                q1_xyzw_now = np.array([q1_local[1], q1_local[2], q1_local[3], q1_local[0]])
                T_b1 = np.eye(4)
                T_b1[:3, 3] = p1_local
                T_b1[:3, :3] = R.from_quat(q1_xyzw_now).as_matrix()
                T_w1 = T_world_base1 @ T_b1
                ref_ee['arm1'] = {'pos': T_w1[:3, 3], 'rot': R.from_matrix(T_w1[:3, :3])}
                
                p2_local, q2_local = fk_single_arm(q_arm2)
                q2_xyzw_now = np.array([q2_local[1], q2_local[2], q2_local[3], q2_local[0]])
                T_b2 = np.eye(4)
                T_b2[:3, 3] = p2_local
                T_b2[:3, :3] = R.from_quat(q2_xyzw_now).as_matrix()
                T_w2 = T_world_base2 @ T_b2
                ref_ee['arm2'] = {'pos': T_w2[:3, 3], 'rot': R.from_matrix(T_w2[:3, :3])}
                
                J_arm1, J_arm2 = None, None
                print("🟢 Following ACTIVATED (from current position)")
            else:
                # --- PAUSE: Stop following, keep current position ---
                active = False
                print("⏸️  Following PAUSED (holding current position)")
        prev_a = a_pressed

        if active:
            debug_counter += 1

            # --- ARM 2 (Right Controller -> Arm 2) ---
            if vr_R is not None and 'pos' in ref_vr['arm2']:
                d_pos_vr = (vr_R[:3, 3] - ref_vr['arm2']['pos']) * 1.2
                # 使用者針對右手臂(Arm2)的明確要求：
                # (根據測試，小球的 Base 座標系跟 Isaac Sim 世界坐標系是完全平行的)
                # 1. VR X+ 應等同於 Base Y- (也就是 World Y-) => dy_world = -d_pos_vr[0]
                # 2. VR Y+ 應等同於 Base Z+ (也就是 World Z+) => dz_world =  d_pos_vr[1]
                # 3. VR Z+ 應等同於 Base X- (也就是 World X-) => dx_world = -d_pos_vr[2]
                
                dx_world =  -d_pos_vr[2] # 對應 VR Z+ -> Base X- (World X-)
                dy_world =  -d_pos_vr[0] # 對應 VR X+ -> Base Y- (World Y-)
                dz_world =  d_pos_vr[1] # 對應 VR Y+ -> Base Z+ (World Z+)
                
                tgt_tip_p_world = ref_ee['arm2']['pos'] + np.array([dx_world, dy_world, dz_world])
                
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
                d_pos_vr = (vr_L[:3, 3] - ref_vr['arm1']['pos']) * 1.2
                # 採用與右手完全相同、經過使用者確認的絕對世界坐標軸對應：
                # (因為目標球是依照世界座標在移動的，左右手把實體對空間的反應方向應該對稱一致)
                dx_world =  -d_pos_vr[2] # 對應 VR Z+ -> World X+
                dy_world =  -d_pos_vr[0] # 對應 VR X+ -> World Y+
                dz_world =  d_pos_vr[1] # 對應 VR Y+ -> World Z+
                
                tgt_tip_p_world = ref_ee['arm1']['pos'] + np.array([dx_world, dy_world, dz_world])
                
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

            # Apply full 18-DOF Target (14 arm + 4 wheel)
            full_q_target = np.concatenate([
                q_arm1, [grip_arm1], 
                q_arm2, [grip_arm2],
                wheel_home  # Keep wheels locked at 0
            ])
            # Clip to ±2π to prevent PhysX setDriveTarget errors
            full_q_target = np.clip(full_q_target, -MAX_DRIVE_TARGET, MAX_DRIVE_TARGET)
            idx = np.array([robot.get_dof_index(n) for n in full_joints], dtype=int)
            robot.set_joint_positions(full_q_target, idx)
            
            # ZMQ Send Action with Real-Active Flag (only 14 arm joints, no wheels)
            # 從搖桿提取底盤速度
            stick = btns.get('rightStick', [0, 0])
            stick_x = stick[0] if isinstance(stick, (list, np.ndarray)) and len(stick) >= 2 else 0.0
            stick_y = stick[1] if isinstance(stick, (list, np.ndarray)) and len(stick) >= 2 else 0.0
            base_linear  = (-stick_y * MAX_LINEAR_VEL)  if abs(stick_y) > STICK_DEADZONE else 0.0
            base_angular = (-stick_x * MAX_ANGULAR_VEL) if abs(stick_x) > STICK_DEADZONE else 0.0

            if socket_pub:
                arm_only_q = np.concatenate([
                    q_arm1, [grip_arm1], 
                    q_arm2, [grip_arm2]
                ])
                socket_pub.send_json({
                    "action": arm_only_q.tolist(), 
                    "real_active": real_active,
                    "record": is_recording,
                    "reset": bool(btns.get('B', False)),
                    "base_vel": [float(base_linear), float(base_angular)],
                    "time": time.time()
                })
            
            # Debug Output
            if debug_counter % 60 == 0:
                print(f"  Grip1 (L): {grip_arm1:.3f} | Grip2 (R): {grip_arm2:.3f}")
                
            if debug_counter % 120 == 0:
                print(f"\n📊 Full 14-DOF Output (Sent via ZMQ):")
                print(f"{np.array2string(full_q_target, precision=4, separator=', ')}\n")

        # Poll vehicle telemetry from Ubuntu
        try:
            vehicle_info = socket_vehicle.recv_json(flags=zmq.NOBLOCK)
        except zmq.Again:
            pass  # No new data

        # ===== Send HUD Data to VR Client (every 10 steps) =====
        if step % 10 == 0:
            ee_pos = ref_ee['arm1']['pos'] if active else np.zeros(3)
            ee_rot = ref_ee['arm1']['rot'].as_euler('xyz') if active else np.zeros(3)
            ws.send_hud({
                "X": float(ee_pos[0]), "Y": float(ee_pos[1]), "Z": float(ee_pos[2]),
                "W": float(ee_rot[0]), "P": float(ee_rot[1]), "R": float(ee_rot[2]),
                "Time": time.strftime("%H:%M:%S"),
                "Active": active,
                "Sending": real_active,
                "Recording": is_recording,
                "Btns": {k: v for k, v in btns.items() if isinstance(v, bool)},
                "BaseLinear": float(base_linear),
                "BaseAngular": float(base_angular),
                "Vehicle": vehicle_info
            })
    
    simulation_app.close()


if __name__ == "__main__":
    main()
