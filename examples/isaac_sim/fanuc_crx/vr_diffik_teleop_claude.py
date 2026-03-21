#!/usr/bin/env python3
"""
VR DiffIK Teleoperation v3 - 使用數值微分計算 Jacobian
因為 CuRobo 的 CudaRobotModelState.jacobian 標註為 "Currently not supported"
所以改用數值微分或 PyTorch autograd 計算 Jacobian

Usage:
    python vr_diffik_teleop_v3.py --robot cr10_ial.yml
"""

try:
    import isaacsim
except ImportError:
    pass

import sys
import torch
import argparse
import os
import time
import json
import threading
import socket
import numpy as np
from scipy.spatial.transform import Rotation as R

from omni.isaac.kit import SimulationApp

parser = argparse.ArgumentParser()
parser.add_argument("--headless_mode", type=str, default=None)
parser.add_argument("--robot", type=str, default="franka.yml")
parser.add_argument("--external_asset_path", type=str, default=None)
parser.add_argument("--external_robot_configs_path", type=str, default=None)
args = parser.parse_args()

simulation_app = SimulationApp({"headless": args.headless_mode is not None, "width": "1920", "height": "1080"})

import carb
from omni.isaac.core import World
from omni.isaac.core.objects import cuboid
from omni.isaac.core.utils.types import ArticulationAction

from helper import add_extensions, add_robot_to_scene
from curobo.util.logger import setup_curobo_logger
from curobo.util.usd_helper import UsdHelper
from curobo.util_file import get_robot_configs_path, get_world_configs_path, join_path, load_yaml
from curobo.geom.types import WorldConfig
from curobo.geom.sdf.world import CollisionCheckerType
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from curobo.types.robot import JointState as RobotJointState
from curobo.types.state import JointState
from curobo.rollout.rollout_base import Goal
from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig

# Fanuc SQL Interface
sys.path.append(r"D:\Github\Gr00T_N1_資料收集")
try:
    from teleop_collector import FanucSQLInterface
except:
    FanucSQLInterface = None


class DifferentialIKController:
    """
    Differential IK Controller using Damped Least Squares (DLS)
    使用數值微分計算 Jacobian
    """
    
    def __init__(
        self, 
        num_joints: int = 6,
        damping: float = 0.05,
        position_gain: float = 1.0,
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
        self.eps = 1e-4  # 數值微分步長
        
    def compute_pose_error(
        self, 
        current_pos: np.ndarray, 
        current_quat: np.ndarray,
        target_pos: np.ndarray, 
        target_quat: np.ndarray
    ) -> np.ndarray:
        """
        計算位姿誤差 Δx (6D)
        current_quat/target_quat: wxyz 格式
        """
        # 位置誤差
        pos_error = (target_pos - current_pos) * self.position_gain
        
        # 姿態誤差 (wxyz -> xyzw for scipy)
        current_r = R.from_quat([current_quat[1], current_quat[2], current_quat[3], current_quat[0]])
        target_r = R.from_quat([target_quat[1], target_quat[2], target_quat[3], target_quat[0]])
        
        error_r = target_r * current_r.inv()
        ori_error = error_r.as_rotvec() * self.orientation_gain
        
        return np.concatenate([pos_error.flatten(), ori_error])
    
    def compute_jacobian_numerical(
        self, 
        fk_func,
        current_joints: np.ndarray,
    ) -> np.ndarray:
        """
        使用數值微分計算 Jacobian
        
        fk_func: 返回 (pos, quat) 的函數，quat 為 wxyz 格式
        """
        jacobian = np.zeros((6, self.num_joints))
        
        # 當前位姿
        pos0, quat0 = fk_func(current_joints)
        r0 = R.from_quat([quat0[1], quat0[2], quat0[3], quat0[0]])  # wxyz -> xyzw
        
        for i in range(self.num_joints):
            # 微小擾動
            joints_perturbed = current_joints.copy()
            joints_perturbed[i] += self.eps
            
            pos1, quat1 = fk_func(joints_perturbed)
            r1 = R.from_quat([quat1[1], quat1[2], quat1[3], quat1[0]])
            
            # 位置 Jacobian
            jacobian[0:3, i] = (pos1 - pos0) / self.eps
            
            # 姿態 Jacobian (使用旋轉向量)
            r_diff = r1 * r0.inv()
            rotvec = r_diff.as_rotvec()
            jacobian[3:6, i] = rotvec / self.eps
            
        return jacobian
    
    def solve(
        self, 
        jacobian: np.ndarray,
        pose_error: np.ndarray,
        current_joints: np.ndarray
    ) -> np.ndarray:
        """
        使用 Damped Least Squares 求解
        Δq = J^T (J J^T + λ²I)^{-1} Δx
        """
        J = jacobian
        λ = self.damping
        
        JJT = J @ J.T
        JJT_damped = JJT + (λ ** 2) * np.eye(6)
        
        try:
            x = np.linalg.solve(JJT_damped, pose_error)
            delta_q = J.T @ x
        except np.linalg.LinAlgError:
            delta_q = J.T @ np.linalg.lstsq(JJT_damped, pose_error, rcond=None)[0]
        
        # 限制最大關節變化
        delta_q_norm = np.linalg.norm(delta_q)
        if delta_q_norm > self.max_delta_q:
            delta_q = delta_q * (self.max_delta_q / delta_q_norm)
        
        return current_joints + delta_q


class SimpleWebSocketServer:
    """VR WebSocket 伺服器"""
    
    def __init__(self, port=8765):
        self.port = port
        self.latest_data = {"r": None, "buttons": {}, "head": None}
        self.running = True
        self.message_to_send = None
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
                print(f"🔗 Quest Connected: {addr}")
                self._handle_client(client)
            except:
                pass

    def _handle_client(self, client):
        try:
            import re, base64, hashlib
            request = client.recv(1024).decode()
            key = re.search(r'Sec-WebSocket-Key: (.+)', request).group(1).strip()
            accept = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
            client.send(f"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Accept: {accept}\r\n\r\n".encode())
            client.setblocking(0)
            while self.running:
                try:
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
                        if msg.get('r'):
                            self.latest_data['r'] = np.array(msg['r']).reshape((4, 4), order='F')
                        if msg.get('buttons'):
                            self.latest_data['buttons'] = msg['buttons']
                        if 'head' in msg and msg['head'] is not None:
                            self.latest_data['head'] = np.array(msg['head']).reshape((4, 4), order='F')
                except BlockingIOError:
                    pass
                except Exception:
                    break

                if self.message_to_send:
                    try:
                        msg = json.dumps(self.message_to_send).encode('utf-8')
                        header = bytearray()
                        header.append(0x81)
                        if len(msg) < 126:
                            header.append(len(msg))
                        elif len(msg) < 65536:
                            header.append(126)
                            header.extend(len(msg).to_bytes(2, 'big'))
                        else:
                            header.append(127)
                            header.extend(len(msg).to_bytes(8, 'big'))
                        client.send(header + msg)
                        self.message_to_send = None
                    except Exception as e:
                        print(f"HUD Send Error: {e}")
                
                time.sleep(0.001)
        except:
            pass
        finally:
            client.close()

    def get_data(self):
        return self.latest_data['r'], self.latest_data['buttons'], self.latest_data.get('head')

    def set_hud_data(self, data):
        self.message_to_send = data


def safe_join_path(path1, path2):
    if isinstance(path2, dict):
        raise ValueError("join_path的第二個參數不能是dict!")
    return os.path.normpath(os.path.join(path1, path2))


def main():
    # ===== Isaac Sim World Setup =====
    my_world = World(stage_units_in_meters=1.0)
    stage = my_world.stage
    xform = stage.DefinePrim("/World", "Xform")
    stage.SetDefaultPrim(xform)
    stage.DefinePrim("/curobo", "Xform")
    my_world.scene.add_default_ground_plane()

    target = cuboid.VisualCuboid(
        "/World/target", 
        position=np.array([0.5, 0, 0.5]),
        orientation=np.array([1, 0, 0, 0]), 
        color=np.array([1, 0, 0]), 
        size=0.05
    )

    setup_curobo_logger("warn")
    tensor_args = TensorDeviceType()
    device = "cuda:0"

    # ===== Load Robot Configuration =====
    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    robot_cfg = load_yaml(safe_join_path(robot_cfg_path, args.robot))
    if "robot_cfg" in robot_cfg:
        robot_cfg = robot_cfg["robot_cfg"]
    if args.external_asset_path:
        robot_cfg["kinematics"]["external_asset_path"] = args.external_asset_path

    j_names = robot_cfg["kinematics"]["cspace"]["joint_names"]
    default_config = robot_cfg["kinematics"]["cspace"]["retract_config"]
    num_joints = len(j_names)

    add_extensions(simulation_app, args.headless_mode)

    # World config
    world_cfg_table = WorldConfig.from_dict(load_yaml(join_path(get_world_configs_path(), "collision_table.yml")))
    world_cfg_table.cuboid[0].pose[2] -= 0.02
    world_cfg1 = WorldConfig.from_dict(load_yaml(join_path(get_world_configs_path(), "collision_table.yml"))).get_mesh_world()
    world_cfg1.mesh[0].name += "_mesh"
    world_cfg1.mesh[0].pose[2] = -10.5
    world_cfg = WorldConfig(cuboid=world_cfg_table.cuboid, mesh=world_cfg1.mesh)

    robot, robot_prim_path = add_robot_to_scene(robot_cfg, my_world)
    my_world.reset()
    my_world.step(render=True)

    # ===== Initialize MPC (僅用於 FK) =====
    print("Initializing CuRobo for FK...")
    mpc_config = MpcSolverConfig.load_from_robot_config(
        robot_cfg, world_cfg,
        use_cuda_graph=True,
        use_cuda_graph_metrics=True,
        use_cuda_graph_full_step=False,
        self_collision_check=True,
        collision_checker_type=CollisionCheckerType.MESH,
        collision_cache={"obb": 30, "mesh": 10},
        use_mppi=True,
        use_lbfgs=False,
        use_es=False,
        store_rollouts=True,
        step_dt=0.02,
    )
    mpc = MpcSolver(mpc_config)
    
    # Warmup
    retract_cfg = mpc.rollout_fn.dynamics_model.retract_config.clone().unsqueeze(0)
    joint_names = mpc.rollout_fn.joint_names
    state = mpc.rollout_fn.compute_kinematics(RobotJointState.from_position(retract_cfg, joint_names=joint_names))
    current_state = RobotJointState.from_position(retract_cfg, joint_names=joint_names)
    retract_pose = Pose(state.ee_pos_seq, quaternion=state.ee_quat_seq)
    
    goal = Goal(
        current_state=current_state,
        goal_state=RobotJointState.from_position(retract_cfg, joint_names=joint_names),
        goal_pose=retract_pose,
    )
    goal_buffer = mpc.setup_solve_single(goal, 1)
    mpc.update_goal(goal_buffer)
    mpc.step(current_state, max_attempts=2)
    
    print("✅ CuRobo FK Ready")

    # ===== FK 函數 (用於計算 Jacobian) =====
    def compute_fk(joint_positions_np):
        """
        計算正向運動學
        輸入: joint_positions (numpy array)
        輸出: (ee_pos, ee_quat) - ee_quat 為 wxyz 格式
        """
        # 轉換為 tensor
        joint_pos_tensor = tensor_args.to_device(joint_positions_np)
        if joint_pos_tensor.dim() == 1:
            joint_pos_tensor = joint_pos_tensor.unsqueeze(0)
        
        # 構建 JointState
        js = RobotJointState.from_position(joint_pos_tensor, joint_names=joint_names)
        
        # 計算 FK
        fk_state = mpc.rollout_fn.compute_kinematics(js)
        
        ee_pos = fk_state.ee_pos_seq.cpu().numpy().flatten()
        ee_quat = fk_state.ee_quat_seq.cpu().numpy().flatten()  # wxyz
        
        return ee_pos, ee_quat

    # ===== Initialize DiffIK Controller =====
    diffik_controller = DifferentialIKController(
        num_joints=num_joints,
        damping=0.05,
        position_gain=1.0,
        orientation_gain=1.0,
        max_delta_q=0.05,
        device=device
    )
    print("✅ DiffIK Controller Ready (使用數值微分計算 Jacobian)")

    # ===== Fanuc SQL Interface =====
    real_robot = None
    sending_to_sql = True
    is_fanuc = "cr10" in args.robot.lower() or "fanuc" in args.robot.lower()
    initial_real_joints = None
    
    if is_fanuc and FanucSQLInterface:
        try:
            real_robot = FanucSQLInterface("127.0.0.1", "sa", "pass", "Fanuc", "COM5")
            print("✅ Fanuc SQL 連線成功")
            
            try:
                res = real_robot.read_robot_state()
                if len(res) == 4:
                    joints_rad, pose, gripper, timestamp = res
                    if np.any(joints_rad != 0):
                        initial_real_joints = joints_rad.copy()
                        print(f"✅ 已讀取真實機器人狀態: {np.degrees(joints_rad).round(1)}")
            except Exception as e:
                print(f"⚠️ 初始同步失敗: {e}")
                
        except Exception as e:
            print(f"⚠️ Fanuc SQL 連線失敗: {e}")
            real_robot = None

    # ===== VR & Control Variables =====
    ws_server = SimpleWebSocketServer()
    active = False
    ref_vr_pos = None
    ref_ee_pos = None
    ref_vr_rot = None      # 參考時的 VR 手柄旋轉
    ref_ee_rot = None      # 參考時的機械臂末端旋轉
    accumulated_rpy = np.zeros(3)
    last_a = False
    last_b = False
    last_x = False
    articulation_controller = None
    step_count = 0
    last_gripper_state = None
    
    # 快取 Jacobian (不需要每幀都計算)
    cached_jacobian = None
    jacobian_update_counter = 0
    JACOBIAN_UPDATE_INTERVAL = 3  # 每 3 幀更新一次 Jacobian

    print("\n" + "=" * 60)
    print("🎮 VR DiffIK Teleoperation (v3 - 手柄姿態直接映射)")
    print("   位置: 手柄位移 → 機械臂末端位移")
    print("   姿態: 手柄旋轉 → 機械臂末端旋轉 (WPR)")
    if real_robot:
        print("📡 Fanuc SQL 輸出: 啟用 (X 鍵切換)")
    print("A=原點重置 | B=啟動/停止 | X=SQL切換")
    print("=" * 60 + "\n")

    # Auto-Start Simulation
    from omni.timeline import get_timeline_interface
    get_timeline_interface().play()
    
    for _ in range(10):
        my_world.step(render=True)

    try:
        while simulation_app.is_running():
            my_world.step(render=True)
            if not my_world.is_playing():
                continue

            step_count += 1
            
            # ===== Robot Initialization =====
            if step_count <= 10:
                robot._articulation_view.initialize()
                articulation_controller = robot.get_articulation_controller()
                idx_list = [robot.get_dof_index(x) for x in j_names]
                
                if initial_real_joints is not None:
                    init_joints = initial_real_joints.copy()
                    init_joints[2] = initial_real_joints[2] + initial_real_joints[1]
                    robot.set_joint_positions(init_joints, idx_list)
                else:
                    robot.set_joint_positions(default_config, idx_list)
                    
                robot._articulation_view.set_max_efforts(
                    values=np.array([5000] * len(idx_list)), 
                    joint_indices=idx_list
                )
                continue

            # ===== Get Current Robot State =====
            sim_js = robot.get_joints_state()
            if sim_js is None:
                continue

            current_joints = sim_js.positions[:num_joints].copy()
            
            # ===== Compute FK =====
            current_ee_pos, current_ee_quat = compute_fk(current_joints)

            # ===== Read VR Input =====
            vr_mat, btns, head_mat = ws_server.get_data()
            target_pos = None
            target_quat = None
            
            if vr_mat is not None:
                vr_pos = vr_mat[:3, 3]
                btn_a = btns.get('A', False)
                btn_b = btns.get('B', False)
                btn_x = btns.get('X', False)
                btn_y = btns.get('Y', False)
                rstick = btns.get('rightStick', [0.0, 0.0])
                lstick = btns.get('leftStick', [0.0, 0.0])
                
                # Y button: Reset to home
                if btn_y:
                    active = False
                    idx_list = [robot.get_dof_index(x) for x in j_names]
                    robot.set_joint_positions(default_config, idx_list)
                    if real_robot and sending_to_sql:
                        try:
                            real_robot.send_joint_positions(np.zeros(6), 'PR[4]')
                        except:
                            pass
                    ref_vr_pos = vr_pos.copy()
                    ref_ee_pos = None
                    ref_vr_rot = None
                    ref_ee_rot = None
                    cached_jacobian = None
                    print("🏠 已歸零")
                    continue

                # X button: Toggle SQL
                if btn_x and not last_x and real_robot:
                    sending_to_sql = not sending_to_sql
                    print(f"📡 SQL 發送: {'開啟' if sending_to_sql else '暫停'}")
                last_x = btn_x

                # A button: Reset origin (校正位置和姿態參考點)
                if btn_a and not last_a:
                    ref_vr_pos = vr_pos.copy()
                    ref_ee_pos = current_ee_pos.copy()
                    
                    # 保存手柄的參考旋轉 (從 4x4 矩陣提取旋轉)
                    ref_vr_rot = R.from_matrix(vr_mat[:3, :3])
                    
                    # 保存機械臂末端的參考旋轉
                    ref_ee_rot = R.from_quat([
                        current_ee_quat[1], current_ee_quat[2], 
                        current_ee_quat[3], current_ee_quat[0]
                    ])
                    
                    accumulated_rpy = ref_ee_rot.as_euler('xyz', degrees=True)
                    cached_jacobian = None
                    print(f"🏠 原點已重置 (位置+姿態)")
                last_a = btn_a

                # B button: Toggle active
                if btn_b and not last_b:
                    active = not active
                    if active:
                        ref_vr_pos = vr_pos.copy()
                        ref_ee_pos = current_ee_pos.copy()
                        
                        # 保存手柄的參考旋轉
                        ref_vr_rot = R.from_matrix(vr_mat[:3, :3])
                        
                        # 保存機械臂末端的參考旋轉
                        ref_ee_rot = R.from_quat([
                            current_ee_quat[1], current_ee_quat[2], 
                            current_ee_quat[3], current_ee_quat[0]
                        ])
                        
                        accumulated_rpy = ref_ee_rot.as_euler('xyz', degrees=True)
                        cached_jacobian = None
                        print("🟢 DiffIK 啟動 (手柄姿態直接映射)")
                    else:
                        print("🔴 停止")
                last_b = btn_b

                # Gripper control
                trig = btns.get('rightTrig', [0.0])[0]
                if real_robot:
                    gripper_open = trig <= 0.5
                    if gripper_open != last_gripper_state:
                        real_robot.send_gripper_command(gripper_open)
                        last_gripper_state = gripper_open

                # ===== Calculate Target Pose =====
                if active and ref_vr_pos is not None and ref_ee_pos is not None:
                    # ===== 位置映射 =====
                    pos_scale = 1.5
                    raw_delta = (vr_pos - ref_vr_pos) * pos_scale
                    
                    # VR to Robot coordinate mapping
                    robot_delta_x = -raw_delta[2]
                    robot_delta_y = -raw_delta[0]
                    robot_delta_z = raw_delta[1]

                    target_pos = ref_ee_pos.copy()
                    target_pos[0] += robot_delta_x
                    target_pos[1] += robot_delta_y
                    target_pos[2] += robot_delta_z

                    # ===== 姿態映射 (手柄旋轉 → 機械臂 WPR) =====
                    if ref_vr_rot is not None and ref_ee_rot is not None:
                        # 當前手柄旋轉
                        current_vr_rot = R.from_matrix(vr_mat[:3, :3])
                        
                        # 計算手柄的相對旋轉 (相對於參考姿態)
                        # delta_rot = current_vr_rot * ref_vr_rot.inv()
                        delta_vr_rot = current_vr_rot * ref_vr_rot.inv()
                        
                        # VR 座標系到機器人座標系的旋轉映射
                        # VR: X=右, Y=上, Z=後
                        # Robot: X=前, Y=左, Z=上
                        # 需要轉換旋轉軸
                        delta_euler_vr = delta_vr_rot.as_euler('xyz', degrees=True)
                        
                        # 修正映射: X/Y對調，Y軸反向
                        delta_euler_robot = np.array([
                            -delta_euler_vr[2],   # VR -Z → Robot W
                            delta_euler_vr[1],    # VR Y → Robot P (原本是X，現對調)
                            -delta_euler_vr[0],   # VR -X → Robot R (原本是Y，現對調，且反向)
                        ])
                        
                        # 應用到參考姿態
                        ref_euler = ref_ee_rot.as_euler('xyz', degrees=True)
                        target_euler = ref_euler + delta_euler_robot
                        
                        accumulated_rpy = target_euler.copy()
                        
                        target_r = R.from_euler('xyz', target_euler, degrees=True)
                    else:
                        # Fallback: 使用當前累積的 RPY
                        target_r = R.from_euler('xyz', accumulated_rpy, degrees=True)
                    
                    tgt_q = target_r.as_quat()  # xyzw
                    target_quat = np.array([tgt_q[3], tgt_q[0], tgt_q[1], tgt_q[2]])  # wxyz

                    # Update visualization
                    target.set_world_pose(position=target_pos, orientation=target_quat)

            # ===== DiffIK Control =====
            if active and target_pos is not None and target_quat is not None:
                # 更新 Jacobian (不需要每幀都計算)
                jacobian_update_counter += 1
                if cached_jacobian is None or jacobian_update_counter >= JACOBIAN_UPDATE_INTERVAL:
                    cached_jacobian = diffik_controller.compute_jacobian_numerical(
                        compute_fk, current_joints
                    )
                    jacobian_update_counter = 0
                
                # 計算位姿誤差
                pose_error = diffik_controller.compute_pose_error(
                    current_ee_pos, current_ee_quat,
                    target_pos, target_quat
                )
                
                # DLS 求解
                new_joints = diffik_controller.solve(
                    jacobian=cached_jacobian,
                    pose_error=pose_error,
                    current_joints=current_joints
                )
                
                # Apply to simulation
                idx_list = [robot.get_dof_index(x) for x in j_names]
                art_action = ArticulationAction(new_joints, joint_indices=idx_list)
                articulation_controller.apply_action(art_action)

                # SQL output to real robot
                if real_robot and sending_to_sql and len(new_joints) == 6:
                    try:
                        joint_deg = np.degrees(new_joints)
                        joint_deg[2] = joint_deg[2] - joint_deg[1]
                        real_robot.send_joint_positions(joint_deg, 'PR[4]')
                    except Exception as e:
                        pass

            # ===== HUD Update =====
            if step_count % 10 == 0:
                try:
                    sim_joints = sim_js.positions[:6] if sim_js is not None else np.zeros(6)
                    
                    pos_error = 0.0
                    if active and target_pos is not None:
                        pos_error = np.linalg.norm(target_pos - current_ee_pos)
                    
                    hud_data = {
                        "hud": {
                            "X": float(current_ee_pos[0] * 1000),
                            "Y": float(current_ee_pos[1] * 1000),
                            "Z": float(current_ee_pos[2] * 1000),
                            "W": float(accumulated_rpy[0]),
                            "P": float(accumulated_rpy[1]),
                            "R": float(accumulated_rpy[2]),
                            "Error": float(pos_error * 1000),
                            "Time": time.strftime("%H:%M:%S"),
                            "Sending": sending_to_sql,
                            "Active": active,
                            "Mode": "DiffIK-v3",
                            "Btns": {"A": last_a, "B": last_b, "X": last_x}
                        },
                        "robot": {
                            "joints": [float(sim_joints[i]) for i in range(6)]
                        }
                    }
                    ws_server.set_hud_data(hud_data)
                except:
                    pass

    except KeyboardInterrupt:
        print("正在關閉...")
    except Exception as e:
        print(f"錯誤: {e}")
        import traceback
        traceback.print_exc()
    finally:
        simulation_app.close()


if __name__ == "__main__":
    main()