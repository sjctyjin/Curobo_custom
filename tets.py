import pandas as pd
import torch
from curobo.types.robot import RobotConfig
from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel
from curobo.types.base import TensorDeviceType

# cuRobo 初始化設定
tensor_args = TensorDeviceType(device="cuda:0", dtype=torch.float32)

urdf_file = "C:/Users/User/Downloads/isaac-sim-4.2/curobo/src/curobo/content/assets/robot/piper_description/urdf/piper_description_d435.urdf"
base_link = "base_link"
ee_link = "link6"

robot_cfg = RobotConfig.from_basic(
    urdf_file, base_link, ee_link, tensor_args
)

kin_model = CudaRobotModel(robot_cfg.kinematics)

# 載入CSV數據 (更改為你的 CSV 檔案路徑)
input_csv = 'gripper_values.csv'
df = pd.read_csv(input_csv)

# 存放結果的list
results = []

# 處理CSV中的每一筆數據
for index, row in df.iterrows():
    joint_values = row.values[:6]  # 提取前6軸的數值
    q_tensor = torch.tensor(joint_values, device=tensor_args.device, dtype=tensor_args.dtype).unsqueeze(0)

    # cuRobo 計算姿態
    state = kin_model.get_state(q_tensor)

    ee_position = state.ee_position.cpu().detach().numpy().flatten()
    ee_quaternion = state.ee_quaternion.cpu().detach().numpy().flatten()

    results.append({
        'joint_1': joint_values[0],
        'joint_2': joint_values[1],
        'joint_3': joint_values[2],
        'joint_4': joint_values[3],
        'joint_5': joint_values[4],
        'joint_6': joint_values[5],
        'ee_x': ee_position[0],
        'ee_y': ee_position[1],
        'ee_z': ee_position[2],
        'ee_qx': ee_quaternion[0],
        'ee_qy': ee_quaternion[1],
        'ee_qz': ee_quaternion[2],
        'ee_qw': ee_quaternion[3],
    })

# 將結果儲存到新的CSV檔案
output_csv = 'computed_poses.csv'
result_df = pd.DataFrame(results)
result_df.to_csv(output_csv, index=False)

print(f"計算完成，結果已儲存於 {output_csv}")
