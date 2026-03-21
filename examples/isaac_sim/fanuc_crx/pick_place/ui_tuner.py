import tkinter as tk
from tkinter import ttk, messagebox
import json
import os

SETTINGS_FILE = "robot_settings.json"

class RobotTunerUI:
    def __init__(self, root):
        self.root = root
        self.root.title("Robot Parameter Tuner 🤖")
        self.root.geometry("500x850")
        
        # Load Settings
        self.settings = self.load_settings()
        
        # Create Notebook (Tabs)
        self.notebook = ttk.Notebook(root)
        self.notebook.pack(pady=10, expand=True, fill="both")
        
        # Frames
        self.safety_frame = ttk.Frame(self.notebook)
        self.calibration_frame = ttk.Frame(self.notebook)
        self.operation_frame = ttk.Frame(self.notebook)
        
        self.notebook.add(self.safety_frame, text="🛡️ Safety")
        self.notebook.add(self.calibration_frame, text="📏 Calibration")
        self.notebook.add(self.operation_frame, text="⚙️ Operation")
        
        self.create_widgets()
        
        # Action Buttons
        btn_frame = ttk.Frame(root)
        btn_frame.pack(fill="x", pady=10, padx=10)
        
        ttk.Button(btn_frame, text="Save Settings 💾", command=self.save_settings).pack(side="left", expand=True, fill="x", padx=5)
        ttk.Button(btn_frame, text="Reload from Disk 🔄", command=self.reload_ui).pack(side="right", expand=True, fill="x", padx=5)

    def load_settings(self):
        if not os.path.exists(SETTINGS_FILE):
            return {
                "safety": {"desktop_height_limit": -0.300},
                "calibration": {"base_offset_x": 0.0, "base_offset_y": 0.0, "base_offset_z": 0.245, "fanuc_correction_z": -225.0},
                "operation": {"detection_confidence": 0.5, "container_overlap_threshold": 0.03, "at_target_wait_steps": 50, "approach_height_offset": 0.10, "container_approach_height": 0.05}
            }
        try:
            with open(SETTINGS_FILE, "r") as f:
                return json.load(f)
        except Exception as e:
            messagebox.showerror("Error", f"Failed to load settings: {e}")
            return {}

    def create_widgets(self):
        # Initialize storage for all tabs
        self.safety_vars = {}
        self.calib_vars = {}
        self.op_vars = {}

        # 1. Safety Tab
        self.add_input(self.safety_frame, "Desktop Height Limit (m)", "desktop_height_limit", self.settings["safety"], 
                       "安全桌面高度限制 (Z軸下限)，低於此高度將被截斷。例如 -0.3 代表 Z > -300mm",step=0.001)

        # 2. Calibration Tab
        self.add_input(self.calibration_frame, "Base Offset X (m)", "base_offset_x", self.settings["calibration"], "基座 X 軸偏移補償", step=0.001)
        self.add_input(self.calibration_frame, "Base Offset Y (m)", "base_offset_y", self.settings["calibration"], "基座 Y 軸偏移補償", step=0.001)
        self.add_input(self.calibration_frame, "Base Offset Z (m)", "base_offset_z", self.settings["calibration"], "基座 Z 軸高度 (Isaac Sim)", step=0.001)
        ttk.Separator(self.calibration_frame, orient="horizontal").pack(fill="x", pady=10)
        ttk.Label(self.calibration_frame, text="📦 Container Placement Offsets", font=("Arial", 10, "bold")).pack(fill="x", padx=10)
        self.add_input(self.calibration_frame, "Container Offset X (m)", "container_offset_x", self.settings["calibration"], "放置容器時的額外 X 偏移", step=0.001)
        self.add_input(self.calibration_frame, "Container Offset Y (m)", "container_offset_y", self.settings["calibration"], "放置容器時的額外 Y 偏移", step=0.001)
        self.add_input(self.calibration_frame, "Container Offset Z (m)", "container_offset_z", self.settings["calibration"], "放置容器時的額外 Z 偏移", step=0.001)
        ttk.Separator(self.calibration_frame, orient="horizontal").pack(fill="x", pady=10)
        self.add_input(self.calibration_frame, "Fanuc Correction Z (mm)", "fanuc_correction_z", self.settings["calibration"], "Fanuc 手臂專用 Z 軸誤差修正 (mm)", step=1.0)
        
        ttk.Separator(self.calibration_frame, orient="horizontal").pack(fill="x", pady=10)
        self.add_checkbox(self.calibration_frame, "Enable Camera TCP Offset", "camera_tcp_offset_enabled", self.settings["calibration"], "啟用相機 TCP 偏移補償")
        self.add_input(self.calibration_frame, "Cam TCP Offset X (mm)", "camera_tcp_offset_x", self.settings["calibration"], "相機 X 軸偏移 (紅)", step=0.001)
        self.add_input(self.calibration_frame, "Cam TCP Offset Y (mm)", "camera_tcp_offset_y", self.settings["calibration"], "相機 Y 軸偏移 (綠)", step=0.001)
        self.add_input(self.calibration_frame, "Cam TCP Offset Z (mm)", "camera_tcp_offset_z", self.settings["calibration"], "相機 Z 軸偏移 (藍)", step=0.001)

        # 3. Operation Tab
        self.add_input(self.operation_frame, "Detection Confidence", "detection_confidence", self.settings["operation"], "AI 偵測信心度閾值 (0.0 ~ 1.0)", step=0.01, min_val=0.1, max_val=1.0)
        self.add_input(self.operation_frame, "Container Overlap (m)", "container_overlap_threshold", self.settings["operation"], "判斷容器被佔用的距離閾值 (m)", step=0.001)
        self.add_input(self.operation_frame, "Wait Steps at Target", "at_target_wait_steps", self.settings["operation"], "到達目標後的等待幀數 (Frames)", step=10, val_type=int)
        ttk.Separator(self.operation_frame, orient="horizontal").pack(fill="x", pady=10)
        self.add_input(self.operation_frame, "Approach Lift Height (m)", "approach_height_offset", self.settings["operation"], "抓取前的抬升高度 (m)", step=0.01)
        self.add_input(self.operation_frame, "Container Approach (m)", "container_approach_height", self.settings["operation"], "放置容器時的抬升高度 (m)", step=0.01)
        
        ttk.Separator(self.operation_frame, orient="horizontal").pack(fill="x", pady=10)
        self.add_input(self.operation_frame, "Detection Query", "detection_query", self.settings["operation"], "偵測目標查詢字串 (使用 . 分隔)", step=None, val_type=str)
        
        ttk.Separator(self.operation_frame, orient="horizontal").pack(fill="x", pady=10)
        self.add_position_input(self.operation_frame, "Intermediate Position (mm)", "intermediate_position_mm", self.settings["operation"], "容器掃描前的中繼點座標 [X, Y, Z] (Fanuc 座標系, mm)")

    def add_input(self, parent, label_text, key, data_source, tooltip="", step=0.1, val_type=float, min_val=None, max_val=None):
        frame = ttk.Frame(parent)
        frame.pack(fill="x", padx=10, pady=5)
        
        lbl = ttk.Label(frame, text=label_text, width=25, anchor="w")
        lbl.pack(side="left")
        
        # Storage
        if key not in self.safety_vars and key not in self.calib_vars and key not in self.op_vars:
            if parent == self.safety_frame: self.safety_vars[key] = tk.StringVar(value=str(data_source.get(key, 0)))
            elif parent == self.calibration_frame: self.calib_vars[key] = tk.StringVar(value=str(data_source.get(key, 0)))
            elif parent == self.operation_frame: self.op_vars[key] = tk.StringVar(value=str(data_source.get(key, 0)))

        var = None
        if parent == self.safety_frame: var = self.safety_vars[key]
        elif parent == self.calibration_frame: var = self.calib_vars[key]
        elif parent == self.operation_frame: var = self.op_vars[key]
        
        entry = ttk.Entry(frame, textvariable=var, width=10)
        entry.pack(side="right")
        
        if tooltip:
            ttk.Label(parent, text=f"   ℹ️ {tooltip}", foreground="gray", font=("Arial", 8)).pack(fill="x", padx=10, pady=(0, 5))

    def add_checkbox(self, parent, label_text, key, data_source, tooltip=""):
        frame = ttk.Frame(parent)
        frame.pack(fill="x", padx=10, pady=5)
        
        # Storage
        if key not in self.calib_vars:
            self.calib_vars[key] = tk.BooleanVar(value=data_source.get(key, False))
        
        chk = ttk.Checkbutton(frame, text=label_text, variable=self.calib_vars[key])
        chk.pack(side="left")
        
        if tooltip:
            ttk.Label(parent, text=f"   ℹ️ {tooltip}", foreground="gray", font=("Arial", 8)).pack(fill="x", padx=10, pady=(0, 5))

    def add_position_input(self, parent, label_text, key, data_source, tooltip=""):
        """新增三軸座標輸入 (X, Y, Z)"""
        frame = ttk.Frame(parent)
        frame.pack(fill="x", padx=10, pady=5)
        
        lbl = ttk.Label(frame, text=label_text, width=25, anchor="w")
        lbl.pack(side="left")
        
        # 取得預設值
        default_pos = data_source.get(key, [717.0, 412.0, 196.0])
        
        # 儲存三個座標的變數
        self.op_vars[f"{key}_x"] = tk.StringVar(value=str(default_pos[0]))
        self.op_vars[f"{key}_y"] = tk.StringVar(value=str(default_pos[1]))
        self.op_vars[f"{key}_z"] = tk.StringVar(value=str(default_pos[2]))

        # X 輸入
        ttk.Label(frame, text="X:").pack(side="left")
        ttk.Entry(frame, textvariable=self.op_vars[f"{key}_x"], width=6).pack(side="left", padx=2)

	# Y 輸入
        ttk.Label(frame, text="Y:").pack(side="left")
        ttk.Entry(frame, textvariable=self.op_vars[f"{key}_y"], width=6).pack(side="left", padx=2)

        # Z 輸入
        ttk.Label(frame, text="Z:").pack(side="left")
        ttk.Entry(frame, textvariable=self.op_vars[f"{key}_z"], width=6).pack(side="left", padx=2)
        
        
        

        
        if tooltip:
            ttk.Label(parent, text=f"   ℹ️ {tooltip}", foreground="gray", font=("Arial", 8)).pack(fill="x", padx=10, pady=(0, 5))

    def save_settings(self):
        new_settings = {
            "safety": {},
            "calibration": {},
            "operation": {}
        }
        
        try:
            # Safety
            for k, v in self.safety_vars.items(): new_settings["safety"][k] = float(v.get())
            
            # Calibration
            for k, v in self.calib_vars.items(): 
                if isinstance(v, tk.BooleanVar):
                     new_settings["calibration"][k] = v.get()
                else:
                    new_settings["calibration"][k] = float(v.get())
            
            # Operation
            for k, v in self.op_vars.items():
                # 跳過座標分量 (會在下面合併處理)
                if k.endswith("_x") or k.endswith("_y") or k.endswith("_z"):
                    continue
                val = v.get()
                if "steps" in k: new_settings["operation"][k] = int(float(val))
                elif "query" in k: new_settings["operation"][k] = val
                else: new_settings["operation"][k] = float(val)
            
            # 合併座標輸入
            if "intermediate_position_mm_x" in self.op_vars:
                new_settings["operation"]["intermediate_position_mm"] = [
                    float(self.op_vars["intermediate_position_mm_x"].get()),
                    float(self.op_vars["intermediate_position_mm_y"].get()),
                    float(self.op_vars["intermediate_position_mm_z"].get())
                ]
                
            with open(SETTINGS_FILE, "w") as f:
                json.dump(new_settings, f, indent=4)
            
            messagebox.showinfo("Success", "Settings saved successfully!\n設定已儲存！請重新啟動主程式以套用。")
            
        except ValueError as e:
            messagebox.showerror("Error", f"Invalid value: {e}")

    def reload_ui(self):
        self.settings = self.load_settings()
        for k, v in self.safety_vars.items(): v.set(self.settings["safety"].get(k, 0))
        for k, v in self.calib_vars.items(): v.set(self.settings["calibration"].get(k, 0))
        for k, v in self.op_vars.items(): v.set(self.settings["operation"].get(k, 0))

if __name__ == "__main__":
    root = tk.Tk()
    app = RobotTunerUI(root)
    root.mainloop()
