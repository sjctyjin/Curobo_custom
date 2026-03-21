# Sim-to-Real Pick & Place Demo (Isaac Sim + Fanuc)

本專案實現了基於 NVIDIA Isaac Sim 和 CuRobo 的機械手臂抓取系統，並透過 SQL 資料庫與真實 Fanuc 機械手臂進行通訊與同步控制。

## 1. 系統架構

- **Simulation**: NVIDIA Isaac Sim 4.2
- **Motion Planning**: CuRobo (CUDA Robot)
- **Vision**: YOLO-World / GroundingDINO (Open-Vocabulary Detection)
- **Communication**: SQL Server (中間層)
- **Hardware**: Fanuc CR-10iA/L + Intel RealSense D435 (Hand-Held)

## 2. 環境需求

- **OS**: Windows 10/11
- **GPU**: NVIDIA RTX 30 Series or better (VRAM > 8GB)
- **Software**:
    - Isaac Sim 4.2.0
    - Python 3.10 (Isaac Sim 內建環境)
    - SQL Server (Standard or Express)
- **Drivers**:
    - NVIDIA Driver (Latest Studio/Game Ready)

## 3. SQL 資料庫配置 (通訊協定)

本系統使用 SQL 資料庫作為 Python 控制端與 Fanuc 手臂控制器 (C# Bridge) 之間的通訊介面。請在 SQL Server 中建立以下資料表：

### A. 機器人狀態表 (`Coord_Status`)
由 C# 程式寫入，Python 讀取。用於回報當前手臂位置。

| Column | Type  | Description |
| :--- | :--- | :--- |
| `X` | float | End-Effector X (mm) |
| `Y` | float | End-Effector Y (mm) |
| `Z` | float | End-Effector Z (mm) |
| `W` | float | End-Effector W (Yaw) |
| `P` | float | End-Effector P (Pitch) |
| `R` | float | End-Effector R (Roll) |
| `J1` - `J6` | float | Joint Angles (Degrees) |

### B. 機器人指令表 (`PR_Status`)
由 Python 寫入，C# 程式讀取並執行。

| Column | Type  | Description |
| :--- | :--- | :--- |
| `PR_No` | varchar | 暫存器編號 (固定使用 `'PR[4]'`) |
| `X_J1` | varchar | Joint 1 Target (Deg) |
| `Y_J2` | varchar | Joint 2 Target (Deg) |
| `Z_J3` | varchar | Joint 3 Target (Deg) - 注意: Fanuc J3 通常是相對值 |
| `W_J4` | varchar | Joint 4 Target (Deg) |
| `P_J5` | varchar | Joint 5 Target (Deg) |
| `R_J6` | varchar | Joint 6 Target (Deg) |
| `move` | char | '1' = New Command, '0' = Idle |
| `moveType` | varchar | 'joint' or 'linear' |
| `time` | datetime | Timestamp |

---

## 4. 關鍵檔案說明

主要程式位於 `curobo/examples/isaac_sim/pick_place/` 目錄下：

| 檔案 | 說明 |
| :--- | :--- |
| `detection_motiongen_demo_double_mod.py` | **主程式入口**。包含狀態機、視覺偵測迴圈、運動規劃與 SQL 通訊邏輯。 |
| `robot_settings.json` | **參數設定檔**。包含校正偏移 (Offset)、安全限制、偵測參數等。 |
| `config.py` | (需自行建立) 包含 SQL 連線字串、模型路徑、相機矩陣等硬編碼設定。 |
| `gripper_control.py` | 夾爪控制模組 (Serial/Modbus)。 |
| `yolo_world_detector.py` | 整合 YOLO-World 的視覺偵測器。 |

## 5. 參數調整指南 (`robot_settings.json`)

若環境或硬體配置改變，請修改 `robot_settings.json`：

```json
{
    "calibration": {
        "base_offset_x": 0.035,   // Sim 與 Real 原點的 X 軸偏差 (m)
        "base_offset_y": 0.02,    // Sim 與 Real 原點的 Y 軸偏差 (m)
        "base_offset_z": 0.245,   // Sim 與 Real 原點的 Z 軸偏差 (m, 桌面高度差)
        
        "container_offset_x": 0.015, // 放置容器時的額外 X 偏移
        "container_offset_y": 0.015, // 放置容器時的額外 Y 偏移
    },
    "safety": {
        "desktop_height_limit": -0.19 // 絕對安全Z軸底限 (Fanuc Frame, m)，低於此值會被強制截斷
    },
    "operation": {
        "detection_confidence": 0.5,    // 視覺偵測信心門檻
        "container_overlap_threshold": 0.06, // 判斷容器是否被佔用的 3D 距離門檻 (m)
        "container_approach_height": 0.06 // 放置時的接近高度 (m)
    }
}
```

## 6. 啟動方式

### 步驟 1: 啟動硬體與通訊
1.  開啟 Fanuc 手臂控制器。
2.  執行 C# 通訊程式 (Fanuc Bridge)，確保 SQL 資料更新正常。
3.  連接 RealSense D435 相機 (USB)。

### 步驟 2: 執行 Python 主程式
在 Isaac Sim 的 Python 環境 (`venv310` 或 `python.bat`) 下執行：

```bash
python examples/isaac_sim/pick_place/detection_motiongen_demo_double_mod.py --robot cr10_ial.yml --sql --confidence 0.2
```

**參數說明：**
- `--robot cr10_ial.yml`: 指定機器人設定檔 (CuRobo)。
- `--sql`: 啟用 SQL 通訊 (連線真實手臂模式)。若不加此參數則為純模擬模式。
- `--confidence 0.2`: 設定偵測信心門檻。

## 7. 常見問題與除錯

1.  **Phase 2 誤判/放錯杯子**：
    -   請檢查 `robot_settings.json` 中的 `container_overlap_threshold`。
    -   程式已內建「空間鎖定 (Spatial Locking)」與「嚴格佔用檢查 (Strict Occupancy)」，確保只會放到 Phase 1 選定的空杯中。

2.  **手臂撞到桌子**：
    -   請立刻檢查 `safety.desktop_height_limit` (預設 -0.19m)。
    -   檢查 `calibration.base_offset_z` 是否正確對應模擬環境與真實桌面的高度差。

3.  **無法連線 SQL**：
    -   檢查 `config.py` 中的 `SQL_CONFIG` 帳號密碼與 IP。
    -   確認 C# Bridge 是否正在運行。
