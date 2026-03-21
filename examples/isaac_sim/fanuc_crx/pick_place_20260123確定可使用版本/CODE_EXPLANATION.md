# 程式碼架構與核心邏輯解析

這份文件旨在協助開發者與研究人員深入理解 `detection_motiongen_demo_double_mod.py` 的程式設計思路與核心演算法。

## 1. 系統核心架構 (System Architecture)

本程式採用 **雙行程 (Dual-Process)** 架構，以確保視覺偵測不阻塞機器人的運動規劃控制迴圈。

```mermaid
graph TD
    subgraph "Process 1: Main Control Loop (Isaac Sim)"
        A[Main Loop] -->|Step| B(State Machine)
        B -->|Command| C[CuRobo MotionGen]
        C -->|Joint Targets| D[Simulated Robot / SQL Bridge]
        D -->|Feedback| B
    end

    subgraph "Process 2: Vision Detection"
        E[Camera Feed] --> F[YOLO-World / DINO]
        F -->|Detections| G[Data Processing]
        G -->|Queue| A
    end

    A <-->|Multiprocessing Queue| G
```

- **Main Loop**: 負責物理模擬步進、狀態機切換、運動路徑規劃 (Motion Generation)。
- **Detection Process**: 獨立運行的 Python Process，負責從相機擷取影像、執行神經網路推論，並將結果寫入 Queue。

## 2. 狀態機邏輯 (Finite State Machine)

程式的核心控制邏輯由 `State` Enum 定義，依序執行完整的抓取流程：

| 狀態 (State) | 描述 | 關鍵邏輯 |
| :--- | :--- | :--- |
| `SCANNING` | 初始掃描 | 等待手臂穩定 -> 觸發偵測 -> 過濾離群值 (IQR Filter) -> 取得目標 (Egg/Ball)。 |
| `APPROACH` | 接近物體 | 使用 CuRobo 規劃路徑至物體上方 (Z+offset)。包含「二階段移動」實驗邏輯。 |
| `AT_TARGET` | 到達抓取點 | 再次確認手臂穩定 -> 下達抓取指令 (Sim/Real) -> 檢查抓取結果。 |
| `MOVE_TO_INTERMEDIATE` | 移動至中繼點 | 抓到物體後，移動到預設的中繼觀測位置，準備尋找容器。 |
| `SCANNING_CONTAINER` | 尋找空容器 | **關鍵演算法區塊**。負責辨識容器 (Cup) 並判斷是否被佔用 (Occupied)。 |
| `APPROACH_CONTAINER` | 接近容器 (Phase 2) | **重要修正**。包含「空間鎖定」與「嚴格佔用檢查」，防止誤放入已滿的容器。 |
| `PLACE_OBJECT` | 放置物體 | 到達容器上方 -> 釋放夾爪。 |
| `RETURNING` | 返回原點 | 回到初始位置，重置所有計數器，準備下一次循環。 |

## 3. 關鍵演算法解析

### A. 容器佔用檢測 (Container Occupancy Logic)
位於 `SCANNING_CONTAINER` 與 `APPROACH_CONTAINER` 狀態。

**問題**：
傳統深度相機 (Depth Camera) 在遇到透明/反光物體（如空杯底、蛋殼反光）時，常會回傳無效深度 (`NaN`) 或錯誤的深度值，導致程式誤判容器為「空」。

**解決方案**：
1.  **寬鬆的障礙物過濾**：
    我們允許偵測到的「內容物」(如 egg, ball) 深度值為 `NaN`。只要 YOLO 偵測到它是障礙物，就納入檢查清單。
2.  **2D Bounding Box 嚴格重疊檢查**：
    當深度資訊不可靠時，我們退回使用 2D 影像空間檢查。
    ```python
    # 核心邏輯
    if bbox_overlap(container, object):
        if object.depth is NaN:
            mark_occupied() # 雖然不知道多深，但既然重疊且深度壞掉，視為障礙
        elif object.depth is Valid:
            check_3d_distance() # 有效深度則進行更精確的 3D 檢查
    ```

### B. Phase 2 空間鎖定 (Spatial Locking)
位於 `APPROACH_CONTAINER` (Phase 2 移動階段)。

**問題**：
當機器人移動到容器上方 (Phase 2) 進行二次精確偵測時，可能會因為視野改變，錯誤地偵測到**旁邊已經放滿球的杯子**，並將球放進去。

**解決方案**：
引入「空間鎖定」機制，強迫機器人只認 Phase 1 選定的那個目標。
```python
# 1. 取得 Phase 1 選定的目標位置
target_xy = saved_phase1_target

# 2. 在 Phase 2 所有偵測結果中，只選距離最近的 (Nearest Neighbor)
locked_container = min(containers, key=lambda c: dist(c, target_xy))

# 3. 如果最近的容器距離 > 10cm (閾值)，則視為目標遺失，放棄放置
if dist > 0.10: abort()
```

## 4. 座標系統轉換 (Coordinate Transforms)

本專案涉及三個主要座標系，必須精確轉換才能讓模擬與真實同步：

1.  **Isaac Sim World Frame (MotionGen)**:
    -   模擬環境的絕對座標。路徑規劃以此為基準。
2.  **Fanuc Robot Base Frame (Real)**:
    -   真實手臂的基底座標。
    -   轉換公式：`Fanuc_Pos = Sim_Pos - Base_Offset`
3.  **Camera Frame (Optical)**:
    -   相機看到的座標。需經過 Hand-Eye Calibration 矩陣轉換回 End-Effector 座標。

**Offset 設定 (`robot_settings.json`)**:
- `base_offset_z`: 非常關鍵。定義了模擬中桌面 (Z=0) 對應到真實手臂的 Z 高度。例如 `0.245` 代表模擬桌面實際上是在真實手臂基座上方 24.5cm 處。

## 5. 常見修改點指引

- **想要增加新的偵測物體？**
    - 修改 `robot_settings.json` 中的 `detection_query`。
    - 修改 `detection_motiongen_demo_double_mod.py` 中的 Label 過濾邏輯 (搜尋 `containers.append` 與 `others.append`)。

- **想要調整抓取高度？**
    - 修改 `robot_settings.json` 中的 `approach_height_offset` (負值代表更靠近桌面)。

- **想要更換夾爪控制協定？**
    - 修改 `gripper_control.py`。目前的實作是基於簡單的 Serial/Modbus 通訊。
