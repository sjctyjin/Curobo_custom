try:
    # Third Party
    import isaacsim
except ImportError:
    pass

# Third Party
import torch
import time
from scipy.spatial.transform import Rotation as R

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
parser.add_argument("--target_pos", type=float, nargs=3, default=[0.5, 0.0, 0.5], help="目標位置 [x y z]")
parser.add_argument("--target_quat", type=float, nargs=4, default=[1.0, 0.0, 0.0, 0.0], help="目標四元數 [w x y z]")
parser.add_argument("--batch_mode", action="store_true", help="批次驗證多個姿態（從檔案讀取）", default=False)
parser.add_argument("--input_file", type=str, default=None, help="批次模式下的輸入檔案（CSV: pos_x,pos_y,pos_z,quat_w,quat_x,quat_y,quat_z）")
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
import numpy as np
from helper import add_extensions, add_robot_to_scene
from omni.isaac.core import World
from omni.isaac.core.objects import cuboid, sphere

# CuRobo
from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel

# from curobo.wrap.reacher.ik_solver import IKSolver, IKSolverConfig
from curobo.geom.sdf.world import CollisionCheckerType
from curobo.geom.types import WorldConfig
from curobo.rollout.rollout_base import Goal
from curobo.types.base import TensorDeviceType
from curobo.types.math import Pose
from curobo.types.robot import JointState, RobotConfig
from curobo.types.state import JointState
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
from curobo.wrap.reacher.motion_gen import MotionGen, MotionGenConfig, MotionGenPlanConfig
from curobo.wrap.reacher.mpc import MpcSolver, MpcSolverConfig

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
    # Third Party
    try:
        from omni.isaac.debug_draw import _debug_draw
    except ImportError:
        from isaacsim.util.debug_draw import _debug_draw

    draw = _debug_draw.acquire_debug_draw_interface()
    # if draw.get_num_points() > 0:
    draw.clear_points()
    cpu_pos = pose.position.cpu().numpy()
    b, _ = cpu_pos.shape
    point_list = []
    colors = []
    for i in range(b):
        # get list of points:
        point_list += [(cpu_pos[i, 0], cpu_pos[i, 1], cpu_pos[i, 2])]
        if success[i].item():
            colors += [(0, 1, 0, 0.25)]
        else:
            colors += [(1, 0, 0, 0.25)]
    sizes = [40.0 for _ in range(b)]

    draw.draw_points(point_list, colors, sizes)

def debug_coordinate_system(robot, ik_solver):
    """打印机器人坐标系信息进行调试"""
    print("\n====== 调试机器人坐标系 ======")
    
    # 检查正向运动学
    retract_cfg = ik_solver.get_retract_config().view(1, -1)
    fk_state = ik_solver.fk(retract_cfg)
    
    # 打印末端执行器位置
    print(f"末端执行器位置: {fk_state.ee_pose.position.cpu().numpy()}")
    print(f"末端执行器方向: {fk_state.ee_pose.quaternion.cpu().numpy()}")
    
    # 打印关节限制
    joint_limits = ik_solver.kinematics.get_joint_limits()
    print("\n关节限制:")
    for i, name in enumerate(ik_solver.kinematics.joint_names):
        lower = joint_limits[0][0, i].item()
        upper = joint_limits[1][0, i].item()
        print(f"  {name}: [{lower:.3f}, {upper:.3f}]")
    
    # 打印世界定义
    print("\n世界坐标定义:")
    print(f"  机器人基座位置: {robot._articulation_view.get_world_poses()[0]}")
    
    # 生成测试点并检查可达性
    print("\n方向测试点可达性:")
    tensor_args = TensorDeviceType()
    # 测试四个方向
    test_points = [
        [0.5, 0.0, 0.5],   # 前方
        [-0.5, 0.0, 0.5],  # 后方
        [0.0, 0.5, 0.5],   # 右侧
        [0.0, -0.5, 0.5],  # 左侧
        [0.0, 0.0, 0.8],   # 上方
        [-0.071,0.708, 0.070, 0.699]    # 下方
    ]
    directions = ["前方", "后方", "右侧", "左侧", "上方", "下方"]
    
    # 使用当前姿态
    sim_js = robot.get_joints_state()
    sim_js_names = robot.dof_names
    cu_js = JointState(
        position=tensor_args.to_device(sim_js.positions),
        velocity=tensor_args.to_device(sim_js.velocities) * 0.0,
        acceleration=tensor_args.to_device(sim_js.velocities) * 0.0,
        jerk=tensor_args.to_device(sim_js.velocities) * 0.0,
        joint_names=sim_js_names,
    )
    
    for i, point in enumerate(test_points):
        # 创建目标姿势
        test_pose = Pose(
            position=tensor_args.to_device([point]),
            quaternion=tensor_args.to_device([[0, 1, 0, 0]]),  # 保持与原来相同的方向
        )
        
        # 尝试解算
        result = ik_solver.solve_batch(test_pose)
        success = result.success.item()
        print(f"  {directions[i]} ({point}): {'可达' if success else '不可达'}")
    
    print("====== 调试结束 ======\n")






def _build_link_sphere_index(robot_cfg):
    """由 yml 的 collision_spheres 建立：全域 sphere 索引 <-> (link, local_idx) 對應表"""
    col_cfg = robot_cfg["kinematics"]
    link_order = []
    if col_cfg.get("collision_link_names", None):
        link_order = col_cfg["collision_link_names"]
    else:
        # 若沒顯式列出，依據 collision_spheres 的 key 順序
        link_order = list(col_cfg["collision_spheres"].keys())

    link2range = {}
    sph2link = []
    start = 0
    for ln in link_order:
        if ln not in col_cfg["collision_spheres"]:
            continue
        n = len(col_cfg["collision_spheres"][ln])
        link2range[ln] = (start, start + n)
        for i in range(n):
            sph2link.append((ln, i))  # (link_name, local_sphere_id)
        start += n
    return link_order, link2range, sph2link





def report_self_collision_pairs(ik_solver, cu_js, robot_cfg, top_k=20, logger=print, eps=0.0):
    """
    列出當前關節配置下的自碰撞『肇事 link 對』。
    - ik_solver: 你的 IKSolver
    - cu_js:     cuRobo JointState（已 get_ordered）
    - robot_cfg: 你 load_yaml 的那份 yml
    - top_k:     列出穿透量最大的前幾對
    - eps:       門檻，>0 可把「非常輕微接觸」也抓出來
    """
    # 1) 取出所有球（按 cuRobo 內部順序）
    sph_list = ik_solver.kinematics.get_robot_as_spheres(cu_js.position)  # list[batch]，每個 batch 是 list[Sphere]
    spheres = sph_list[0]

    # 把 centers (N,3) & radii (N,1) 組成 tensor
    centers = []
    radii = []
    for s in spheres:
        p = s.position
        if isinstance(p, torch.Tensor):
            p = p.detach().squeeze().float()
            if p.numel() == 3:
                centers.append(p)
            else:
                centers.append(p.view(-1)[:3])
        else:
            p = np.asarray(p).reshape(-1)[:3]
            centers.append(torch.tensor(p, dtype=torch.float32, device=cu_js.position.device))
        radii.append(float(s.radius))
    centers = torch.stack(centers).to(cu_js.position.device)            # (N,3)
    radii  = torch.tensor(radii, device=centers.device).view(-1, 1)     # (N,1)
    N = centers.shape[0]

    # 2) 建立索引映射（global_sphere_idx -> (link_name, local_id)）
    link_order, link2range, sph2link = _build_link_sphere_index(robot_cfg)

    # 3) 忽略表（self_collision_ignore）
    ignore = robot_cfg["kinematics"].get("self_collision_ignore", {})
    def _ignored(la, lb):
        return (la in ignore and lb in ignore[la]) or (lb in ignore and la in ignore[lb]) or (la == lb)

    # 4) 若有 per-link buffer，套用到半徑（等效：r_eff = r + buffer）
    per_buf = robot_cfg["kinematics"].get("self_collision_buffer", {})
    buf_vec = torch.zeros_like(radii)
    if per_buf:
        for idx, (ln, _) in enumerate(sph2link):
            buf_vec[idx, 0] = float(per_buf.get(ln, 0.0))
    r_eff = radii + buf_vec  # (N,1)

    # 5) 計算兩兩距離與穿透量
    with torch.no_grad():
        D = torch.cdist(centers, centers, p=2)               # (N,N)
        Rsum = r_eff + r_eff.transpose(0,1)                  # (N,N)
        penetration = Rsum - D                               # >0 代表穿透

    # 6) 收集所有「未被 ignore 且 穿透>eps」的對 (i<j)
    pairs = []
    for i in range(N):
        for j in range(i+1, N):
            la, li = sph2link[i]
            lb, lj = sph2link[j]
            if _ignored(la, lb):
                continue
            pen = penetration[i, j].item()
            if pen > eps:
                pairs.append((pen, i, j, la, li, lb, lj))

    if not pairs:
        logger("[SELF-COLLISION] 當前姿態：無自碰撞。")
        return

    # 7) 依穿透量由大到小排序並印出
    pairs.sort(key=lambda x: x[0], reverse=True)
    logger("======== 自碰撞報告（Top {}）========".format(min(top_k, len(pairs))))
    for k, (pen, i, j, la, li, lb, lj) in enumerate(pairs[:top_k]):
        d = D[i, j].item()
        rs = Rsum[i, j].item()
        logger(f"[{k:02d}] {la}[s{li}]  <->  {lb}[s{lj}]   pen={pen:.4f}  (dist={d:.4f}, rsum={rs:.4f})  球索引=({i},{j})")
    logger("==================================")

def main():
    try:
        # 设置基本日志级别
        setup_curobo_logger("warn")
        
        # 首先加载扩展，确保在世界创建前完成
        add_extensions(simulation_app, args.headless_mode)
        
        # 创建世界和场景（簡化，只需為了IK初始化）
        my_world = World(stage_units_in_meters=1.0)
        stage = my_world.stage

        xform = stage.DefinePrim("/World", "Xform")
        stage.SetDefaultPrim(xform)
        stage.DefinePrim("/curobo", "Xform")

        # 初始化变量
        tensor_args = TensorDeviceType()

        # 加载机器人配置
        robot_cfg = load_yaml(join_path(get_robot_configs_path(), args.robot))["robot_cfg"]
        j_names = robot_cfg["kinematics"]["cspace"]["joint_names"]
        default_config = robot_cfg["kinematics"]["cspace"]["retract_config"]

        # 加载世界配置（可選，如果不需要障礙物檢查，可以移除）
        world_cfg_table = WorldConfig.from_dict(
            load_yaml(join_path(get_world_configs_path(), "collision_table.yml"))
        )
        world_cfg_table.cuboid[0].pose[2] -= 0.002
        world_cfg1 = WorldConfig.from_dict(
            load_yaml(join_path(get_world_configs_path(), "collision_table.yml"))
        ).get_mesh_world()
        world_cfg1.mesh[0].name += "_mesh"
        world_cfg1.mesh[0].pose[2] = -10.5
        world_cfg = WorldConfig(cuboid=world_cfg_table.cuboid, mesh=world_cfg1.mesh)

        # 添加机器人到场景
        robot, robot_prim_path = add_robot_to_scene(robot_cfg, my_world)
        
        # 初始化物理引擎
        my_world.reset()
        for _ in range(5):
            my_world.step(render=False)  # headless模式，不需render

        # 初始化机器人
        print("正在初始化机器人...")
        if hasattr(robot, "_articulation_view"):
            robot._articulation_view.initialize()
        idx_list = [robot.get_dof_index(x) for x in j_names]
        robot.set_joint_positions(default_config, idx_list)
        for _ in range(10):
            my_world.step(render=False)

        # 创建IK求解器
        print("初始化IK求解器...")
        ik_config = IKSolverConfig.load_from_robot_config(
            robot_cfg,
            None,
            rotation_threshold=0.05,
            position_threshold=0.005,
            num_seeds=20,
            self_collision_check=False,  # 開啟自碰撞檢查，加強驗證
            self_collision_opt=False,
            tensor_args=tensor_args,
            use_cuda_graph=True,
        )
        ik_solver = IKSolver(ik_config)

        # 預熱IK求解器（可選，但有助加速）
        print("预热IK求解器...")
        retract_cfg = ik_solver.get_retract_config().view(1, -1)
        test_pose = ik_solver.fk(retract_cfg).ee_pose
        ik_solver.solve(test_pose)

        # 設定目標姿態
        print("\n開始姿態位置驗證...")
        if args.batch_mode and args.input_file:
            # 批次模式：從CSV讀取多個姿態
            import pandas as pd
            df = pd.read_csv(args.input_file, header=None)
            positions = df.iloc[:, :3].values
            quaternions = df.iloc[:, 3:].values
            goal_poses = Pose(
                position=tensor_args.to_device(positions),
                quaternion=tensor_args.to_device(quaternions),
            )
            result = ik_solver.solve_batch(goal_poses)
            for i in range(len(result.success)):
                success = result.success[i].item()
                print(f"姿態 {i}: 位置={positions[i]}, 姿態={quaternions[i]} -> {'可達' if success else '不可達'}")
                if success:
                    print(f"  解的關節角度: {result.solution[i].cpu().numpy()}")
                else:
                    # 檢查自碰撞（使用原函數）
                    cu_js = JointState.from_position(result.solution[i].unsqueeze(0))  # 假設解
                    report_self_collision_pairs(ik_solver, cu_js, robot_cfg, top_k=5, logger=print, eps=0.0)
        else:
            # 單一模式
            ee_translation_goal = args.target_pos
            ee_orientation_goal = args.target_quat
            ik_goal = Pose(
                position=tensor_args.to_device(ee_translation_goal),
                quaternion=tensor_args.to_device(ee_orientation_goal),
            )
            result = ik_solver.solve(ik_goal)  # 使用solve() for single pose
            success = result.success.item()
            print(f"目標位置={ee_translation_goal}, 姿態={ee_orientation_goal} -> {'可達' if success else '不可達'}")
            print(f"求解時間: {result.solve_time} 秒")
            if success:
                print(f"解的關節角度: {result.solution.cpu().numpy()}")
            else:
                # 額外診斷：檢查自碰撞或奇異點
                sim_js = robot.get_joints_state()
                sim_js_names = robot.dof_names
                cu_js = JointState(
                    position=tensor_args.to_device(sim_js.positions),
                    velocity=tensor_args.to_device(sim_js.velocities) * 0.0,
                    joint_names=sim_js_names,
                )
                cu_js = cu_js.get_ordered_joint_state(ik_solver.kinematics.joint_names)
                report_self_collision_pairs(ik_solver, cu_js, robot_cfg, top_k=5, logger=print, eps=0.0)
                print("可能原因: 超出工作空間、關節限位、奇異配置或自碰撞。試試微調姿態。")

        simulation_app.close()
    
    except Exception as e:
        print(f"程序執行過程中出現錯誤: {e}")
        simulation_app.close()


if __name__ == "__main__":
    main()