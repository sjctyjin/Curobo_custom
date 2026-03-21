from omni.isaac.kit import SimulationApp

# 啟動 Isaac Sim 模擬器 (必須在導入其他 omni 模組前執行)
simulation_app = SimulationApp({"headless": False})

import numpy as np
from omni.isaac.core import World
from omni.isaac.core.objects import FixedCuboid, DynamicCylinder
from omni.isaac.core.utils.stage import add_reference_to_stage, get_current_stage
from omni.isaac.core.utils.prims import get_prim_at_path
from pxr import Gf, UsdGeom, Sdf

def main():
    # 1. 初始化世界
    world = World()
    world.scene.add_default_ground_plane()

    # ==========================================
    # 2. 載入機器人 (包含夾爪)
    # ==========================================
    # 使用者提供的路徑
    robot_usd_path = r"C:\\Users\\User\\Downloads\\isaac-sim-4.2\\curobo\\src\\curobo\\content\\assets\\robot\\crx_description\\crx10ia_l.xx\\crx10ia_l.xx.usd"
    
    print(f"正在載入機器人: {robot_usd_path}")
    add_reference_to_stage(usd_path=robot_usd_path, prim_path="/World/Robot")
    
    # 設定機器人位置 (原點)
    robot_prim = get_prim_at_path("/World/Robot")
    if robot_prim:
        xform = UsdGeom.Xformable(robot_prim)
        # 檢查是否已經有 Translate Op
        translate_op = None
        for op in xform.GetOrderedXformOps():
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
                translate_op = op
                break
        
        if translate_op:
            translate_op.Set(Gf.Vec3d(0.0, 0.0, 0.0))
        else:
            xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))

    # ==========================================
    # 3. 建立場景物件 (桌子 + 寶特瓶)
    # ==========================================
    
    # 桌子參數
    table_height = 0.8  # 桌高 80cm
    table_width = 1.0
    table_depth = 0.6
    table_pos_x = 0.8   # 機器人前方 80cm
    
    # 加入桌子 (FixedCuboid)
    # 注意: position 是中心點，所以 Z = height / 2
    world.scene.add(
        FixedCuboid(
            prim_path="/World/Table",
            name="table",
            position=np.array([table_pos_x, 0, table_height / 2]),
            scale=np.array([table_depth, table_width, table_height]),
            color=np.array([0.7, 0.7, 0.7]) # 灰色
        )
    )

    # 寶特瓶參數
    bottle_height = 0.20 # 20cm
    bottle_radius = 0.03 # 3cm
    
    # 加入寶特瓶 (DynamicCylinder)
    # 放在桌子正上方
    world.scene.add(
        DynamicCylinder(
            prim_path="/World/Bottle",
            name="bottle",
            position=np.array([table_pos_x, 0, table_height + bottle_height / 2]),
            scale=np.array([bottle_radius, bottle_radius, bottle_height]),
            color=np.array([0.0, 0.0, 1.0]), # 藍色
            mass=0.5
        )
    )
    # ==========================================
    # 4. 加入 D435 相機 (Eye-in-Hand 模式)
    # ==========================================
    # 在 Isaac ROS 範例或 V-SLAM 應用中，相機通常是「綁定」在機器人身上的。
    # 這代表相機 Prim 必須是機器人 Link Prim 的「子節點」。
    
    # 1. 尋找機器人的末端法蘭 (Flange/Tool0)
    # 我們需要把相機裝在手掌部位，這樣它才會跟著手移動
    robot_prim_path = "/World/Robot"
    stage = get_current_stage()
    
    # 常見的末端 Link 名稱，我們會嘗試搜尋
    possible_link_names = ["tool0", "flange", "link_6", "Link_6", "wrist_3_link"]
    target_link_path = None
    
    # 簡單遍歷搜尋
    for link_name in possible_link_names:
        # 嘗試拼湊路徑 (這取決於 USD 的結構，可能需要遞迴搜尋)
        # 這裡假設結構是 /World/Robot/crx10ia_l/link_6 或是扁平的
        # 我們用 Usd.PrimRange 搜尋整個機器人樹
        robot_prim = stage.GetPrimAtPath(robot_prim_path)
        if not robot_prim.IsValid():
            print(f"⚠️ 找不到機器人 Prim: {robot_prim_path}")
            break
            
        from pxr import Usd
        for prim in Usd.PrimRange(robot_prim):
            if prim.GetName().endswith(link_name):
                target_link_path = prim.GetPath().pathString
                print(f"✅ 找到末端 Link: {target_link_path}")
                break
        if target_link_path:
            break
            
    if not target_link_path:
        print("⚠️ 找不到末端 Link，將相機架設於固定位置")
        camera_parent_path = "/World" # Fallback
    else:
        camera_parent_path = target_link_path

    # 2. 在該 Link 下建立相機
    # 這樣相機就會繼承 Link 的移動 (Rigid Attachment)
    camera_name = "D435_EyeInHand"
    camera_prim_path = f"{camera_parent_path}/{camera_name}"
    
    cam_prim = UsdGeom.Camera.Define(stage, camera_prim_path).GetPrim()
    
    # 3. 設定 D435 參數
    # D435 RGB: FOV ~69度 (水平)
    # Formula: FOV = 2 * atan(h_aperture / (2 * focal))
    # 若 Focal = 14mm, 則 h_aperture = 19.24mm
    camera_obj = UsdGeom.Camera(cam_prim)
    camera_obj.GetFocalLengthAttr().Set(14.0)
    camera_obj.GetHorizontalApertureAttr().Set(19.24) 
    
    # 4. 設定「相對」位置 (Relative Pose)
    xform = UsdGeom.Xformable(cam_prim)
    xform.ClearXformOpOrder()
    
    # Translate: 
    # 假設 Z 是法蘭前方 (Tool Direction), Y 是法蘭上方
    # 我們把相機放在法蘭「上方 10cm」並「往後退 5cm」(避免撞到夾爪根部)
    xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.10, -0.05)) 
    
    # Rotate: 
    # USD 相機預設是看向 -Z 軸
    # 機器人法蘭預設 Z 軸是前方
    # 1. 先繞 X 軸轉 0 度? 不，如果相機看 -Z，我們要它看 +Z (法蘭前方)，需要繞 Y 轉 180 度 (或是 X 180)
    # 2. 接著要「往下看」夾爪尖端。如果相機在上方 (Y+)，要往下看 (Rot X)
    # 試試: 繞 Y 轉 180 (轉向前方), 再繞 X 轉 -20 (低頭)
    # 注意旋轉順序，這裡使用 Euler XYZ
    xform.AddRotateXYZOp().Set(Gf.Vec3d(-20, 180, 0))

    print(f"✅ 已建立 Eye-in-Hand 相機: {camera_prim_path}")

    # 5. (選用) 加入紅色方塊標記
    visual_cube_path = f"{camera_prim_path}/Visual"
    # 注意：這裡不能用 world.scene.add(FixedCuboid)，因為那是用絕對路徑建立
    # 我們直接用 USD API 建立一個 Cube 作為子節點
    cube = UsdGeom.Cube.Define(stage, visual_cube_path)
    UsdGeom.Xformable(cube).AddScaleOp().Set(Gf.Vec3d(0.09, 0.025, 0.025))
    # 設定紅色
    from pxr import UsdShade
    material = UsdShade.Material.Define(stage, f"{visual_cube_path}/RedMat")
    shader = UsdShade.Shader.Define(stage, f"{visual_cube_path}/RedMat/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set((1.0, 0.0, 0.0))
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI(cube).Bind(material)

    # ==========================================
    # 5. 切換視角
    # ==========================================
    simulation_app.update()
    
    from omni.kit.viewport.utility import get_active_viewport
    viewport = get_active_viewport()
    if viewport:
        viewport.camera_path = camera_prim_path
        print(f"✅ 已切換視角至: {camera_prim_path}")

    # ==========================================
    # 6. 執行模擬
    # ==========================================
    world.reset()
    print("模擬開始... 按 Ctrl+C 停止")
    
    while simulation_app.is_running():
        world.step(render=True)
    
    simulation_app.close()

if __name__ == "__main__":
    main()
