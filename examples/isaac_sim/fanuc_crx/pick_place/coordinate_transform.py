#!/usr/bin/env python3
"""
================================================================================
Coordinate Transform Module
================================================================================

將相機座標系的點轉換到機器人基座座標系

轉換公式:
    P_base = T_base_ee × T_ee_camera × P_camera

其中:
    - P_camera: 相機座標系下的點 (來自 RealSense + YOLOv8)
    - T_ee_camera: 手眼標定矩陣 (相機相對於末端執行器)
    - T_base_ee: 機器人當前末端位姿 (從正向運動學取得)
    - P_base: 機器人基座座標系下的點 (用於 MotionGen 規劃)
"""

import numpy as np
from scipy.spatial.transform import Rotation as R
from typing import List, Tuple, Optional
from math import cos, sin, pi


class MatrixHandEyeTransform:
    """
    使用 4x4 變換矩陣的手眼標定座標轉換器
    
    與使用者之前成功的算法完全一致:
    1. end_to_base = pose_robot(rx, ry, rz, x, y, z)  # 從 WPR 角度計算
    2. RT_chess_to_base = end_to_base @ cam2end
    3. posecoord = RT_chess_to_base @ [camx, camy*-1, camz, 1]
    """
    
    def __init__(
        self,
        camera_to_end_matrix: List[List[float]],
        position_unit: str = "m",
        swap_camera_xy: bool = False,
        negate_camera_x: bool = False,
        negate_camera_y: bool = False,
        negate_camera_z: bool = False,  # 🔑 新增：相機 Z 軸方向
        negate_result_z: bool = False,
        camera_tcp_offset_mm: float = 0.0  # 相機 X 軸偏移 (mm)
    ):
        """
        初始化手眼轉換矩陣
        
        Args:
            camera_to_end_matrix: 4x4 變換矩陣 (從手眼標定結果)
            position_unit: 位置單位 "m" 或 "mm"
            swap_camera_xy: 是否交換相機 X 和 Y 座標
            negate_camera_x: 是否對相機 X 座標取反
            negate_camera_y: 是否對相機 Y 座標取反
            negate_camera_z: 是否對相機 Z 座標取反 (相機朝下時需要)
            negate_result_z: 是否翻轉結果的 Z 軸方向
            camera_tcp_offset_mm: 相機 X 軸到 TCP 的偏移 (mm)，會沿著末端 X 方向補償
        """
        self.cam2end = np.array(camera_to_end_matrix, dtype=np.float64)
        self.swap_camera_xy = swap_camera_xy
        self.negate_camera_x = negate_camera_x
        self.negate_camera_y = negate_camera_y
        self.negate_camera_z = negate_camera_z
        self.negate_result_z = negate_result_z
        self.camera_tcp_offset_mm = camera_tcp_offset_mm
        
        # 🔑 不要轉換單位！保持 mm
        # end_to_base 用 mm，cam2end 也要用 mm
        # (原本的 /1000 造成單位不匹配 bug)
        
        print(f"✅ MatrixHandEyeTransform initialized")
        print(f"   swap_xy={swap_camera_xy}, negate_x={negate_camera_x}, negate_y={negate_camera_y}, negate_z={negate_camera_z}")
        if camera_tcp_offset_mm != 0:
            print(f"   camera_tcp_offset = {camera_tcp_offset_mm}mm")
    
    @staticmethod
    def myRPY2R_robot(x: float, y: float, z: float) -> np.ndarray:
        """
        從歐拉角計算旋轉矩陣 (與使用者之前的算法完全相同)
        
        Args:
            x, y, z: 歐拉角 (radians)
            
        Returns:
            3x3 rotation matrix: R = Rz @ Ry @ Rx
        """
        Rx = np.array([
            [1, 0, 0],
            [0, cos(x), -sin(x)],
            [0, sin(x), cos(x)]
        ])
        Ry = np.array([
            [cos(y), 0, sin(y)],
            [0, 1, 0],
            [-sin(y), 0, cos(y)]
        ])
        Rz = np.array([
            [cos(z), -sin(z), 0],
            [sin(z), cos(z), 0],
            [0, 0, 1]
        ])
        return Rz @ Ry @ Rx
    
    @staticmethod
    def pose_robot(x_deg: float, y_deg: float, z_deg: float, 
                   Tx: float, Ty: float, Tz: float) -> np.ndarray:
        """
        從位姿計算變換矩陣 (與使用者之前的算法完全相同)
        
        Args:
            x_deg, y_deg, z_deg: 歐拉角 (degrees) - 對應 SQL 的 W, P, R
            Tx, Ty, Tz: 位置 (對應 SQL 的 X, Y, Z)
            
        Returns:
            4x4 transformation matrix
        """
        thetaX = x_deg / 180.0 * pi
        thetaY = y_deg / 180.0 * pi
        thetaZ = z_deg / 180.0 * pi
        
        R = MatrixHandEyeTransform.myRPY2R_robot(thetaX, thetaY, thetaZ)
        t = np.array([[Tx], [Ty], [Tz]])
        
        RT1 = np.column_stack([R, t])  # 列合併
        RT1 = np.row_stack((RT1, np.array([0, 0, 0, 1])))
        return RT1
    
    def transform_point(
        self,
        point_camera: np.ndarray,
        ee_position_mm: np.ndarray,
        ee_wpr: Tuple[float, float, float]
    ) -> np.ndarray:
        """
        將相機座標系的點轉換到機器人基座座標系
        
        與使用者之前的算法完全相同:
        end_to_base = pose_robot(rx, ry, rz, x, y, z)  # rx=W, ry=P, rz=R
        RT_chess_to_base = end_to_base @ cam2end
        posecoord = RT_chess_to_base @ [camx, camy*-1, camz, 1]
        
        Args:
            point_camera: [x, y, z] 相機座標系下的點 (m)
            ee_position_mm: [x, y, z] 當前末端位置 (mm, 與 SQL 一致)
            ee_wpr: (W, P, R) 當前末端姿態 (degrees) - Fanuc 格式
            
        Returns:
            [x, y, z] 機器人基座座標系下的點 (m)
        """
        # 提取 W, P, R
        w, p, r = ee_wpr
        
        # 精簡 DEBUG: 顯示 CAM 座標和 EE 位姿
        cam_mm = [point_camera[0]*1000, point_camera[1]*1000, point_camera[2]*1000]
        print(f"  [Transform] CAM(mm)=[{cam_mm[0]:.0f}, {cam_mm[1]:.0f}, {cam_mm[2]:.0f}]")
        print(f"  [Transform] EE_pos(mm)=[{ee_position_mm[0]:.0f}, {ee_position_mm[1]:.0f}, {ee_position_mm[2]:.0f}], WPR=({w:.1f}, {p:.1f}, {r:.1f})")
        
        # 建立 end_to_base 變換矩陣
        # Fanuc WPR: W=Yaw(繞Z), P=Pitch(繞Y), R=Roll(繞X)
        # myRPY2R_robot(x, y, z) 計算 Rz @ Ry @ Rx
        # 所以需要傳入 (R, P, W) 來得到正確的 Rz(W) @ Ry(P) @ Rx(R)
        end_to_base = self.pose_robot(r, p, w, 
                                       ee_position_mm[0], ee_position_mm[1], ee_position_mm[2])
        
        # 完整轉換: RT_chess_to_base = end_to_base @ cam2end
        RT_chess_to_base = end_to_base @ self.cam2end
        
        # 準備相機座標 (轉換成 mm)
        camx = point_camera[0] * 1000.0  # m -> mm
        camy = point_camera[1] * 1000.0
        camz = point_camera[2] * 1000.0
        
        # 交換 X 和 Y (如果相機旋轉了 90°)
        if self.swap_camera_xy:
            camx, camy = camy, camx
        
        # 對相機座標取反
        if self.negate_camera_x:
            camx = camx * -1
        if self.negate_camera_y:
            camy = camy * -1
        if self.negate_camera_z:
            camz = camz * -1  # 🔑 相機 Z 朝向物體（下），機器人 Z 朝上
        
        
        # 轉換點: posecoord = RT_chess_to_base @ [camx, camy, camz, 1]
        posecoord = RT_chess_to_base @ np.array([camx, camy, camz, 1.0])
        
        # 翻轉結果的 Z 軸方向 (如果啟用)
        if self.negate_result_z:
            posecoord[2] = -posecoord[2]
        
        # 補償相機到 TCP 的偏移 (沿著末端 X 方向)
        # 這個偏移會隨著機器人姿態變化對應到不同的基座軸
        if self.camera_tcp_offset_mm != 0:
            # 從 end_to_base 取得末端 X 方向的單位向量 (旋轉矩陣的第一列)
            ee_x_direction = end_to_base[:3, 0]  # 末端 X 軸在基座座標系中的方向
            # 沿著末端 X 方向補償
            posecoord[:3] += ee_x_direction * self.camera_tcp_offset_mm
        # 精簡 DEBUG: 輸出轉換結果
        result_mm = posecoord[:3]
        print(f"  [Transform] BASE(mm)=[{result_mm[0]:.0f}, {result_mm[1]:.0f}, {result_mm[2]:.0f}]")
        
        # 返回結果 (mm -> m)
        return posecoord[:3] / 1000.0


class HandEyeTransform:
    """
    手眼標定座標轉換器
    
    處理 eye-in-hand 配置的座標轉換:
    相機固定在機器人末端執行器上
    """
    
    def __init__(
        self,
        position: List[float],
        orientation: List[float],
        orientation_format: str = "xyzw",
        flip_camera_z: bool = False,
        flip_camera_x: bool = False,
        flip_camera_y: bool = False,
        use_simple_axis_remap: bool = False,
        axis_remap: dict = None
    ):
        """
        初始化手眼轉換矩陣
        
        Args:
            position: [x, y, z] 相機相對於 EE 的位置 (m)
            orientation: 四元數 [x, y, z, w] 或 [w, x, y, z]
            orientation_format: "xyzw" 或 "wxyz"
            flip_camera_z: 是否翻轉相機 Z 軸
            flip_camera_x: 是否翻轉相機 X 軸
            flip_camera_y: 是否翻轉相機 Y 軸
            use_simple_axis_remap: 使用簡化的軸對應代替四元數旋轉
            axis_remap: 軸對應配置 (當 use_simple_axis_remap=True 時使用)
        """
        self.position = np.array(position)
        self.flip_camera_z = flip_camera_z
        self.flip_camera_x = flip_camera_x
        self.flip_camera_y = flip_camera_y
        self.use_simple_axis_remap = use_simple_axis_remap
        self.axis_remap = axis_remap or {}
        
        # 處理四元數格式
        if orientation_format == "xyzw":
            self.orientation = np.array(orientation)  # [x, y, z, w]
        else:  # wxyz
            # 轉換 [w, x, y, z] -> [x, y, z, w]
            self.orientation = np.array([
                orientation[1], orientation[2], orientation[3], orientation[0]
            ])
        
        # 建立轉換矩陣 T_ee_camera
        self.T_ee_camera = self._build_transform_matrix(
            self.position, self.orientation
        )
        
        print(f"✅ HandEyeTransform initialized")
        print(f"   Position: {self.position}")
        if use_simple_axis_remap:
            print(f"   ⚠️ Using simple axis remapping (bypassing quaternion rotation)")
            print(f"   Axis remap: Robot X from camera {self.axis_remap.get('robot_x_from', '?')} * {self.axis_remap.get('robot_x_sign', 1)}")
            print(f"               Robot Y from camera {self.axis_remap.get('robot_y_from', '?')} * {self.axis_remap.get('robot_y_sign', 1)}")
            print(f"               Robot Z from camera {self.axis_remap.get('robot_z_from', '?')} * {self.axis_remap.get('robot_z_sign', 1)}")
        else:
            print(f"   Orientation (xyzw): {self.orientation}")
            if flip_camera_z:
                print(f"   ⚠️ Camera Z-axis flip enabled")
            if flip_camera_x:
                print(f"   ⚠️ Camera X-axis flip enabled")
            if flip_camera_y:
                print(f"   ⚠️ Camera Y-axis flip enabled")
    
    def _build_transform_matrix(
        self,
        position: np.ndarray,
        orientation_xyzw: np.ndarray
    ) -> np.ndarray:
        """
        建立 4x4 齊次轉換矩陣
        
        Args:
            position: [x, y, z]
            orientation_xyzw: [x, y, z, w] 四元數
            
        Returns:
            4x4 transformation matrix
        """
        T = np.eye(4)
        
        # 旋轉矩陣
        rotation = R.from_quat(orientation_xyzw)
        T[:3, :3] = rotation.as_matrix()
        
        # 平移向量
        T[:3, 3] = position
        
        return T
    
    def transform_point(
        self,
        point_camera: np.ndarray,
        ee_position: np.ndarray,
        ee_orientation: np.ndarray,
        ee_orientation_format: str = "wxyz"
    ) -> np.ndarray:
        """
        將相機座標系的點轉換到機器人基座座標系
        
        Args:
            point_camera: [x, y, z] 相機座標系下的點 (m)
            ee_position: [x, y, z] 當前末端執行器位置 (m)
            ee_orientation: 末端執行器姿態四元數
            ee_orientation_format: "wxyz" 或 "xyzw"
            
        Returns:
            [x, y, z] 機器人基座座標系下的點 (m)
        """
        point_cam = np.array(point_camera)
        
        # 如果使用簡化軸對應，直接轉換 (不使用四元數旋轉)
        if self.use_simple_axis_remap:
            # 取得相機座標
            cam_x, cam_y, cam_z = point_cam
            cam_axes = {'x': cam_x, 'y': cam_y, 'z': cam_z}
            
            # 應用軸對應
            robot_x = cam_axes.get(self.axis_remap.get('robot_x_from', 'x'), cam_x) * self.axis_remap.get('robot_x_sign', 1)
            robot_y = cam_axes.get(self.axis_remap.get('robot_y_from', 'y'), cam_y) * self.axis_remap.get('robot_y_sign', 1)
            robot_z = cam_axes.get(self.axis_remap.get('robot_z_from', 'z'), cam_z) * self.axis_remap.get('robot_z_sign', 1)
            
            # 加上 EE 位置偏移 (直接加在基座座標上)
            point_base = np.array([
                ee_position[0] + robot_x + self.position[0],
                ee_position[1] + robot_y + self.position[1],
                ee_position[2] + robot_z + self.position[2]
            ])
            
            return point_base
        
        # 否則使用原來的四元數旋轉方法
        if self.flip_camera_x:
            point_cam[0] = -point_cam[0]
        if self.flip_camera_y:
            point_cam[1] = -point_cam[1]
        if self.flip_camera_z:
            point_cam[2] = -point_cam[2]
        
        # 處理 EE 四元數格式
        if ee_orientation_format == "wxyz":
            ee_quat_xyzw = np.array([
                ee_orientation[1], ee_orientation[2], 
                ee_orientation[3], ee_orientation[0]
            ])
        else:
            ee_quat_xyzw = np.array(ee_orientation)
        
        # 建立 T_base_ee
        T_base_ee = self._build_transform_matrix(ee_position, ee_quat_xyzw)
        
        # 完整轉換: T_base_camera = T_base_ee × T_ee_camera
        T_base_camera = T_base_ee @ self.T_ee_camera
        
        # 轉換點: P_base = T_base_camera × P_camera
        point_camera_homo = np.append(point_cam, 1.0)  # [x, y, z, 1]
        point_base_homo = T_base_camera @ point_camera_homo
        
        return point_base_homo[:3]
    
    def transform_points(
        self,
        points_camera: List[np.ndarray],
        ee_position: np.ndarray,
        ee_orientation: np.ndarray,
        ee_orientation_format: str = "wxyz"
    ) -> List[np.ndarray]:
        """
        批次轉換多個點
        
        Args:
            points_camera: 相機座標系下的點列表
            ee_position: 當前末端執行器位置
            ee_orientation: 末端執行器姿態四元數
            ee_orientation_format: "wxyz" 或 "xyzw"
            
        Returns:
            機器人基座座標系下的點列表
        """
        return [
            self.transform_point(
                p, ee_position, ee_orientation, ee_orientation_format
            )
            for p in points_camera
        ]
    
    def get_camera_pose_in_base(
        self,
        ee_position: np.ndarray,
        ee_orientation: np.ndarray,
        ee_orientation_format: str = "wxyz"
    ) -> Tuple[np.ndarray, np.ndarray]:
        """
        取得相機在基座座標系下的位姿
        
        Args:
            ee_position: 當前末端執行器位置
            ee_orientation: 末端執行器姿態
            ee_orientation_format: 四元數格式
            
        Returns:
            (position, orientation_xyzw) 相機在基座座標系下的位姿
        """
        # 處理 EE 四元數格式
        if ee_orientation_format == "wxyz":
            ee_quat_xyzw = np.array([
                ee_orientation[1], ee_orientation[2], 
                ee_orientation[3], ee_orientation[0]
            ])
        else:
            ee_quat_xyzw = np.array(ee_orientation)
        
        T_base_ee = self._build_transform_matrix(ee_position, ee_quat_xyzw)
        T_base_camera = T_base_ee @ self.T_ee_camera
        
        position = T_base_camera[:3, 3]
        rotation = R.from_matrix(T_base_camera[:3, :3])
        orientation = rotation.as_quat()  # [x, y, z, w]
        
        return position, orientation


def create_transform_from_config():
    """
    從 config.py 載入手眼標定參數並建立轉換器
    
    Returns:
        HandEyeTransform instance
    """
    from config import HAND_EYE_CALIBRATION
    
    return HandEyeTransform(
        position=HAND_EYE_CALIBRATION["position"],
        orientation=HAND_EYE_CALIBRATION["orientation"],
        orientation_format="xyzw"
    )


# ============================================================================
# 測試函數
# ============================================================================
def test_transform():
    """
    測試座標轉換功能
    """
    print("=" * 60)
    print("Testing HandEyeTransform")
    print("=" * 60)
    
    # 使用提供的手眼標定結果
    transform = HandEyeTransform(
        position=[0.12142311617797727, -0.023341429749995462, -0.16501492365535353],
        orientation=[0.005581126917816015, -0.003395373611343122, 0.7109463078837011, 0.7032159481744562],
        orientation_format="xyzw"
    )
    
    # 模擬的末端執行器位姿 (基座座標系下)
    # 假設機器人末端在 [0.5, 0, 0.3]，姿態向下
    ee_position = np.array([0.5, 0.0, 0.3])
    ee_orientation = np.array([0.0, 1.0, 0.0, 0.0])  # wxyz, pointing down
    
    # 相機座標系下的測試點: 正前方 0.3m
    point_camera = np.array([0.0, 0.0, 0.3])
    
    print(f"\nTest Input:")
    print(f"  EE Position: {ee_position}")
    print(f"  EE Orientation (wxyz): {ee_orientation}")
    print(f"  Point in Camera Frame: {point_camera}")
    
    # 轉換
    point_base = transform.transform_point(
        point_camera, ee_position, ee_orientation, "wxyz"
    )
    
    print(f"\nResult:")
    print(f"  Point in Base Frame: {point_base}")
    
    # 取得相機在基座座標系下的位姿
    cam_pos, cam_ori = transform.get_camera_pose_in_base(
        ee_position, ee_orientation, "wxyz"
    )
    print(f"\nCamera in Base Frame:")
    print(f"  Position: {cam_pos}")
    print(f"  Orientation (xyzw): {cam_ori}")
    
    print("\n" + "=" * 60)
    print("Test completed!")
    print("=" * 60)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--test", action="store_true", help="Run test")
    args = parser.parse_args()
    
    if args.test:
        test_transform()
    else:
        print("Usage: python coordinate_transform.py --test")
