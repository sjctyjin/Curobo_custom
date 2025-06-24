import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib import cm
from mpl_toolkits.mplot3d import Axes3D

# 讀取 CSV 檔案
data = pd.read_csv('computed_poses.csv')

# 提取 XYZ 軸
x = data['ee_x'].values
y = data['ee_y'].values
z = data['ee_z'].values

# 設定顏色漸層（紅到藍）
colors = plt.get_cmap('cool')(np.linspace(0, 1, len(x)))

# 建立圖形
fig = plt.figure(figsize=(10, 8))
ax = fig.add_subplot(111, projection='3d')

# 繪製 3D 點
ax.scatter(x, y, z, c=colors, s=30)

# 起點與終點標記
ax.text(x[0], y[0], z[0], 'Start', color='red', fontsize=12, weight='bold')
ax.text(x[-1], y[-1], z[-1], 'End', color='blue', fontsize=12, weight='bold')

# 標籤與標題
ax.set_title('3D Trajectory of End-Effector', fontsize=14)
ax.set_xlabel('X')
ax.set_ylabel('Y')
ax.set_zlabel('Z')

# 顯示圖形
plt.show()
