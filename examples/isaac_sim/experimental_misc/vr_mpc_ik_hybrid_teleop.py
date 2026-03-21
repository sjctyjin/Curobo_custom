#!/usr/bin/env python3
"""
VR MPC+IK Hybrid Teleoperation
- MPC: 即時追蹤位置 (MOVING 模式)
- IK: 精確調整姿態 (STATIC 模式)

Usage:
python examples/isaac_sim/vr_mpc_ik_hybrid_teleop.py --robot cr10_ial.yml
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
from enum import Enum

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
from curobo.rollout.rollout_base import Goal
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from curobo.types.robot import JointState as RobotJointState
from curobo.types.state import JointState
from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig

# Fanuc SQL Interface
sys.path.append(r"D:\Github\Gr00T_N1_資料收集")
try:
    from teleop_collector import FanucSQLInterface
except:
    FanucSQLInterface = None


# ===== Control Mode Enum =====
class ControlMode(Enum):
    MOVING = "MOVING"      # MPC active
    SETTLING = "SETTLING"  # Transition period
    STATIC = "STATIC"      # IK active for orientation


# ===== WebSocket Server for VR =====
class SimpleWebSocketServer:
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
    my_world = World(stage_units_in_meters=1.0)
    stage = my_world.stage
    xform = stage.DefinePrim("/World", "Xform")
    stage.SetDefaultPrim(xform)
    stage.DefinePrim("/curobo", "Xform")
    my_world.scene.add_default_ground_plane()

    target = cuboid.VisualCuboid("/World/target", position=np.array([0.5, 0, 0.5]),
                                  orientation=np.array([0, 1, 0, 0]), color=np.array([1, 0, 0]), size=0.05)

    setup_curobo_logger("warn")
    usd_help = UsdHelper()
    tensor_args = TensorDeviceType()

    robot_cfg_path = args.external_robot_configs_path or get_robot_configs_path()
    robot_cfg = load_yaml(safe_join_path(robot_cfg_path, args.robot))
    if "robot_cfg" in robot_cfg:
        robot_cfg = robot_cfg["robot_cfg"]
    if args.external_asset_path:
        robot_cfg["kinematics"]["external_asset_path"] = args.external_asset_path

    j_names = robot_cfg["kinematics"]["cspace"]["joint_names"]
    default_config = robot_cfg["kinematics"]["cspace"]["retract_config"]

    add_extensions(simulation_app, args.headless_mode)

    world_cfg_table = WorldConfig.from_dict(load_yaml(join_path(get_world_configs_path(), "collision_table.yml")))
    
    world_cfg_table.cuboid[0].pose[2] -= 0.02
    world_cfg1 = WorldConfig.from_dict(load_yaml(join_path(get_world_configs_path(), "collision_table.yml"))).get_mesh_world()
    world_cfg1.mesh[0].name += "_mesh"
    world_cfg1.mesh[0].pose[2] = -10.5
    world_cfg = WorldConfig(cuboid=world_cfg_table.cuboid, mesh=world_cfg1.mesh)

    robot, robot_prim_path = add_robot_to_scene(robot_cfg, my_world)
    my_world.reset()
    my_world.step(render=True)

    # ===== MPC Initialization =====
    print("Initializing MPC...")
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
    print("✅ MPC Ready")

    # 注意: 不使用 IK Solver 以避免 CUDA Graph 衝突
    # 在 STATIC 模式下改用直接關節控制
    ik_solver = None

    usd_help.load_stage(my_world.stage)
    add_extensions(simulation_app, args.headless_mode)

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

    # VR & Control Variables
    ws_server = SimpleWebSocketServer()
    active = False
    ref_vr_pos = None
    ref_ee_pos = None
    ref_head_forward = np.array([0.0, 0.0, -1.0])  # 參考時的頭盔前方向量
    ref_head_right = np.array([1.0, 0.0, 0.0])     # 參考時的頭盔右方向量
    accumulated_rpy = np.zeros(3)
    last_a = False
    last_b = False
    last_x = False
    articulation_controller = None
    cmd_state_full = None
    step = 0
    
    # ===== Control Mode State Machine =====
    control_mode = ControlMode.MOVING
    settling_start_time = None
    position_history = []
    SETTLING_DURATION = 0.5  # seconds
    POSITION_THRESHOLD = 0.005  # 5mm
    last_mpc_joints = None  # Store last MPC joint positions for IK mode
    
    # IK target orientation (controlled by joystick in STATIC mode)
    ik_target_rpy = np.zeros(3)

    print("\n" + "=" * 60)
    print("🎮 VR MPC+IK Hybrid Teleop")
    print("   MOVING: MPC 即時跟隨位置")
    print("   STATIC: IK 精確調整姿態")
    if real_robot:
        print("📡 Fanuc SQL 輸出: 啟用 (X 鍵切換)")
    print("A=原點重置 | B=啟動/停止 | X=SQL切換 | 搖桿=姿態(STATIC)")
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

            step += 1
            if step <= 10:
                robot._articulation_view.initialize()
                articulation_controller = robot.get_articulation_controller()
                idx_list = [robot.get_dof_index(x) for x in j_names]
                
                if initial_real_joints is not None:
                    init_joints = initial_real_joints.copy()
                    init_joints[2] = initial_real_joints[2] + initial_real_joints[1]
                    robot.set_joint_positions(init_joints, idx_list)
                else:
                    robot.set_joint_positions(default_config, idx_list)
                    
                robot._articulation_view.set_max_efforts(values=np.array([5000] * len(idx_list)), joint_indices=idx_list)
                continue

            # Get simulation joint state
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

            # Get current end-effector pose
            fk_state = mpc.rollout_fn.compute_kinematics(cu_js)
            current_ee_pos = fk_state.ee_pos_seq.cpu().numpy().flatten()
            current_ee_quat = fk_state.ee_quat_seq.cpu().numpy().flatten()

            # Read VR input
            vr_mat, btns, head_mat = ws_server.get_data()
            target_pos = None
            target_quat = None
            joystick_active = False
            
            # 使用右手柄矩陣作為座標系參考 (因為 head_mat 可能無法取得)
            # 當用戶面向機器人時，手柄的方向應該與用戶面向一致
            ctrl_forward = np.array([0.0, 0.0, -1.0])  # 預設前方
            ctrl_right = np.array([1.0, 0.0, 0.0])     # 預設右方
            
            # 優先使用 head_mat，若無則用 vr_mat (右手柄)
            orientation_mat = head_mat if head_mat is not None else vr_mat
            
            if orientation_mat is not None:
                # 從矩陣提取前方向量 (負Z軸) 和右方向量 (X軸)
                # 只取 XZ 平面的分量 (忽略 Y，只考慮水平旋轉)
                ctrl_forward = np.array([-orientation_mat[0, 2], 0, -orientation_mat[2, 2]])
                ctrl_right = np.array([orientation_mat[0, 0], 0, orientation_mat[2, 0]])
                # 正規化
                fwd_len = np.linalg.norm(ctrl_forward)
                right_len = np.linalg.norm(ctrl_right)
                if fwd_len > 0.01:
                    ctrl_forward = ctrl_forward / fwd_len
                if right_len > 0.01:
                    ctrl_right = ctrl_right / right_len

            if vr_mat is not None:
                vr_pos = vr_mat[:3, 3]
                btn_a = btns.get('A', False)
                btn_b = btns.get('B', False)
                btn_x = btns.get('X', False)
                btn_y = btns.get('Y', False)
                rstick = btns.get('rightStick', [0.0, 0.0])
                lstick = btns.get('leftStick', [0.0, 0.0])
                
                joystick_deadzone = 0.1
                joystick_active = (abs(rstick[0]) > joystick_deadzone or 
                                   abs(rstick[1]) > joystick_deadzone or
                                   abs(lstick[0]) > joystick_deadzone or 
                                   abs(lstick[1]) > joystick_deadzone)

                # Y button: Reset to home
                if btn_y:
                    active = False
                    control_mode = ControlMode.MOVING
                    idx_list = [robot.get_dof_index(x) for x in j_names]
                    robot.set_joint_positions(default_config, idx_list)
                    if real_robot and sending_to_sql:
                        try:
                            real_robot.send_joint_positions(np.zeros(6), 'PR[4]')
                        except:
                            pass
                    ref_vr_pos = vr_pos.copy()
                    ref_ee_pos = None
                    print("🏠 已歸零")
                    continue

                # X button: Toggle SQL
                if btn_x and not last_x and real_robot:
                    sending_to_sql = not sending_to_sql
                    print(f"📡 SQL 發送: {'開啟' if sending_to_sql else '暫停'}")
                last_x = btn_x

                # A button: Reset origin (重新校正座標系)
                if btn_a and not last_a:
                    ref_vr_pos = vr_pos.copy()
                    ref_ee_pos = current_ee_pos.copy()
                    ref_head_forward = ctrl_forward.copy()  # 保存當前方向
                    ref_head_right = ctrl_right.copy()
                    r_obj = R.from_quat([current_ee_quat[1], current_ee_quat[2], current_ee_quat[3], current_ee_quat[0]])
                    accumulated_rpy = r_obj.as_euler('xyz', degrees=True)
                    ik_target_rpy = accumulated_rpy.copy()
                    src = "頭盔" if head_mat is not None else "手柄"
                    print(f"🏠 原點已重置 (使用{src}方向)")
                    print(f"   前方: [{ref_head_forward[0]:.2f}, {ref_head_forward[1]:.2f}, {ref_head_forward[2]:.2f}]")
                    print(f"   右方: [{ref_head_right[0]:.2f}, {ref_head_right[1]:.2f}, {ref_head_right[2]:.2f}]")
                last_a = btn_a

                # B button: Toggle active
                if btn_b and not last_b:
                    active = not active
                    if active:
                        ref_vr_pos = vr_pos.copy()
                        ref_ee_pos = current_ee_pos.copy()
                        ref_head_forward = ctrl_forward.copy()
                        ref_head_right = ctrl_right.copy()
                        r_obj = R.from_quat([current_ee_quat[1], current_ee_quat[2], current_ee_quat[3], current_ee_quat[0]])
                        accumulated_rpy = r_obj.as_euler('xyz', degrees=True)
                        ik_target_rpy = accumulated_rpy.copy()
                        control_mode = ControlMode.MOVING
                        print("🟢 啟動 (MOVING 模式)")
                    else:
                        print("🔴 停止")
                last_b = btn_b

                # Gripper control
                trig = btns.get('rightTrig', [0.0])[0]
                if real_robot:
                    gripper_open = trig <= 0.5
                    if not hasattr(main, 'last_gripper_state'):
                        main.last_gripper_state = None
                    if gripper_open != main.last_gripper_state:
                        real_robot.send_gripper_command(gripper_open)
                        main.last_gripper_state = gripper_open

                # Calculate target position
                if active and ref_vr_pos is not None:
                    pos_scale = 1.5
                    raw_delta = (vr_pos - ref_vr_pos) * pos_scale
                    
                    # ===== 座標映射 =====
                    # VR Z 軸 (頭盔前方) → 機器人 X 軸 (前方)
                    # VR X 軸 (頭盔右方) → 機器人 Y 軸 (右方)  
                    # VR Y 軸 (上下) → 機器人 Z 軸 (不變)
                    
                    robot_delta_x = -raw_delta[2]  # VR -Z (頭盔前) → Robot +X
                    robot_delta_y = -raw_delta[0]  # VR -X (頭盔左) → Robot +Y (修正方向)
                    robot_delta_z = raw_delta[1]   # VR +Y (上) → Robot +Z

                    target_pos = ref_ee_pos.copy()
                    target_pos[0] += robot_delta_x
                    target_pos[1] += robot_delta_y
                    target_pos[2] += robot_delta_z

                    # ===== State Machine Logic =====
                    position_history.append(target_pos.copy())
                    if len(position_history) > 30:
                        position_history.pop(0)
                    
                    # Calculate position delta (movement detection)
                    pos_delta = 0.0
                    if len(position_history) >= 10:
                        pos_delta = np.linalg.norm(position_history[-1] - position_history[-10])
                    
                    # State transitions
                    if control_mode == ControlMode.MOVING:
                        # In MOVING mode - transition to SETTLING if nearly stopped
                        if pos_delta < POSITION_THRESHOLD:
                            settling_start_time = time.time()
                            control_mode = ControlMode.SETTLING
                            
                    elif control_mode == ControlMode.SETTLING:
                        # In SETTLING mode - transition based on movement or time
                        if pos_delta > POSITION_THRESHOLD * 2:
                            control_mode = ControlMode.MOVING
                        elif time.time() - settling_start_time > SETTLING_DURATION:
                            control_mode = ControlMode.STATIC
                            last_mpc_joints = sim_js.positions[:6].copy()
                            ik_target_rpy = accumulated_rpy.copy()
                            print("📍 進入 STATIC 模式 (搖桿調整姿態)")
                            
                    elif control_mode == ControlMode.STATIC:
                        # In STATIC mode - transition back to MOVING if significant movement
                        if pos_delta > POSITION_THRESHOLD * 3:
                            # ===== 同步當前姿態到 MPC 目標 =====
                            # 從當前末端四元數計算 RPY，避免姿態跳回
                            current_r = R.from_quat([current_ee_quat[1], current_ee_quat[2], 
                                                     current_ee_quat[3], current_ee_quat[0]])
                            accumulated_rpy = current_r.as_euler('xyz', degrees=True)
                            ik_target_rpy = accumulated_rpy.copy()
                            print(f"🏃 進入 MOVING 模式 (姿態同步: W={accumulated_rpy[0]:.1f}° P={accumulated_rpy[1]:.1f}° R={accumulated_rpy[2]:.1f}°)")
                            control_mode = ControlMode.MOVING

                    # ===== Orientation Control Based on Mode =====
                    if control_mode == ControlMode.STATIC and joystick_active:
                        # IK mode: Joystick controls orientation precisely
                        rot_speed = 2.0
                        ik_target_rpy[0] += lstick[1] * rot_speed
                        ik_target_rpy[1] += -rstick[1] * rot_speed
                        ik_target_rpy[2] += -rstick[0] * rot_speed
                        accumulated_rpy = ik_target_rpy.copy()
                    elif control_mode == ControlMode.MOVING and joystick_active:
                        # MPC mode: Joystick also updates orientation goal
                        rot_speed = 1.5
                        accumulated_rpy[0] += lstick[1] * rot_speed
                        accumulated_rpy[1] += -rstick[1] * rot_speed
                        accumulated_rpy[2] += -rstick[0] * rot_speed

                    target_r = R.from_euler('xyz', accumulated_rpy, degrees=True)
                    tgt_q = target_r.as_quat()
                    target_quat = [tgt_q[3], tgt_q[0], tgt_q[1], tgt_q[2]]

                    target.set_world_pose(position=target_pos, orientation=np.array(target_quat))

            # ===== Execute Control Based on Mode =====
            if active and target_pos is not None and target_quat is not None:
                
                if control_mode in [ControlMode.MOVING, ControlMode.SETTLING]:
                    # ===== MPC Mode =====
                    ik_goal = Pose(
                        position=tensor_args.to_device(target_pos),
                        quaternion=tensor_args.to_device(target_quat),
                    )
                    goal_buffer.goal_pose.copy_(ik_goal)
                    mpc.update_goal(goal_buffer)

                    if cmd_state_full is None:
                        current_state.copy_(cu_js)
                    else:
                        partial = cmd_state_full.get_ordered_joint_state(mpc.rollout_fn.joint_names)
                        current_state.copy_(partial)
                        current_state.joint_names = partial.joint_names

                    mpc_result = mpc.step(current_state, max_attempts=2)
                    cmd_state_full = mpc_result.js_action

                    idx_list = [robot.get_dof_index(x) for x in sim_js_names if x in cmd_state_full.joint_names]
                    common_js = [x for x in sim_js_names if x in cmd_state_full.joint_names]
                    cmd_state = cmd_state_full.get_ordered_joint_state(common_js)
                    joint_positions = cmd_state.position.view(-1).cpu().numpy()

                    art_action = ArticulationAction(joint_positions, joint_indices=idx_list)
                    articulation_controller.apply_action(art_action)
                    
                    last_mpc_joints = joint_positions.copy()

                    # SQL output
                    if real_robot and sending_to_sql and len(joint_positions) == 6:
                        try:
                            joint_deg = np.degrees(joint_positions)
                            joint_deg[2] = joint_deg[2] - joint_deg[1]
                            real_robot.send_joint_positions(joint_deg, 'PR[4]')
                        except Exception as e:
                            pass

                elif control_mode == ControlMode.STATIC:
                    # ===== 直接控制 J4/J5/J6 (無需 IK) =====
                    if last_mpc_joints is not None and joystick_active:
                        # 直接修改 J4/J5/J6 關節角度
                        new_joints = last_mpc_joints.copy()
                        rot_speed = 0.02  # 弧度/幀
                        
                        # J4: 左搖桿上下
                        # J5: 右搖桿上下
                        # J6: 右搖桿左右
                        new_joints[3] += lstick[1] * rot_speed   # J4
                        new_joints[4] += -rstick[1] * rot_speed  # J5
                        new_joints[5] += -rstick[0] * rot_speed  # J6
                        
                        # Apply to simulation
                        idx_list = [robot.get_dof_index(x) for x in j_names]
                        art_action = ArticulationAction(new_joints, joint_indices=idx_list)
                        articulation_controller.apply_action(art_action)
                        
                        last_mpc_joints = new_joints.copy()

                        # SQL output
                        if real_robot and sending_to_sql and len(new_joints) == 6:
                            try:
                                joint_deg = np.degrees(new_joints)
                                joint_deg[2] = joint_deg[2] - joint_deg[1]
                                real_robot.send_joint_positions(joint_deg, 'PR[4]')
                            except:
                                pass

            # ===== HUD Update (含關節角度給 URDF Viewer) =====
            if step % 10 == 0:
                try:
                    # 取得當前模擬機器人的關節角度
                    sim_joints = sim_js.positions[:6] if sim_js is not None else np.zeros(6)
                    
                    hud_data = {
                        "hud": {
                            "X": float(current_ee_pos[0] * 1000),
                            "Y": float(current_ee_pos[1] * 1000),
                            "Z": float(current_ee_pos[2] * 1000),
                            "W": float(accumulated_rpy[0]),
                            "P": float(accumulated_rpy[1]),
                            "R": float(accumulated_rpy[2]),
                            "Time": time.strftime("%H:%M:%S"),
                            "Sending": sending_to_sql,
                            "Active": active,
                            "Mode": control_mode.value,
                            "Btns": {"A": last_a, "B": last_b, "X": last_x}
                        },
                        # 機器人關節角度 (弧度) - 給 VR URDF Viewer 使用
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
