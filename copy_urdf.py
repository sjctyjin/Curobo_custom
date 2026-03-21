import shutil
import os

src = r"d:\Github\Gr00T_N1_資料收集\dual_piper_for_vr_7dof.urdf"
dst = r"C:\Users\User\Downloads\isaac-sim-4.2\curobo\src\curobo\content\assets\robot\dual_piper_description\dual_piper_for_vr_7dof.urdf"

print(f"Copying from {src} to {dst}")
try:
    shutil.copy(src, dst)
    print("Success!")
except Exception as e:
    print(f"Error: {e}")
