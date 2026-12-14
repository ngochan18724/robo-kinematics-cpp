import matplotlib
matplotlib.use("Agg")  # Bắt buộc cho môi trường không có giao diện đồ họa (GitHub Actions)

import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

df = pd.read_csv("build/trajectory.csv")
...
ani.save("simulation.gif", writer="pillow", fps=12)


# Đọc dữ liệu quỹ đạo từ C++
df = pd.read_csv("trajectory.csv")

fig = plt.figure(figsize=(8, 6))
ax = fig.add_subplot(111, projection='3d')

# Vẽ vật cản hình cầu (khớp với tọa độ trong main.cpp)
u, v = np.mgrid[0:2*np.pi:20j, 0:np.pi:10j]
obs_x = 0.35 + 0.12 * np.cos(u) * np.sin(v)
obs_y = 0.00 + 0.12 * np.sin(u) * np.sin(v)
obs_z = 0.35 + 0.12 * np.cos(v)

# Đường quỹ đạo của đầu công tác (End-Effector: j6)
ee_x, ee_y, ee_z = df['j6_x'].values, df['j6_y'].values, df['j6_z'].values

def update(frame):
    ax.clear()
    ax.set_xlim([-0.5, 0.7])
    ax.set_ylim([-0.6, 0.6])
    ax.set_zlim([0.0, 0.8])
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.set_title(f'6-DOF Kinematics & RRT* Path Planning (Step {frame}/{len(df)-1})')

    # Vẽ vật cản
    ax.plot_surface(obs_x, obs_y, obs_z, color='red', alpha=0.4)

    # Vẽ toàn bộ đường quỹ đạo mục tiêu và vết đã đi qua
    ax.plot(ee_x, ee_y, ee_z, 'g--', alpha=0.3, label='Planned RRT* Path')
    ax.plot(ee_x[:frame+1], ee_y[:frame+1], ee_z[:frame+1], 'g-', linewidth=2, label='Executed Trajectory')

    # Lấy tọa độ 7 điểm khớp (từ Base j0 đến End-Effector j6)
    row = df.iloc[frame]
    xs = [row[f'j{i}_x'] for i in range(7)]
    ys = [row[f'j{i}_y'] for i in range(7)]
    zs = [row[f'j{i}_z'] for i in range(7)]

    # Vẽ cánh tay robot
    ax.plot(xs, ys, zs, '-o', color='#1f77b4', linewidth=4, markersize=6, label='6-DOF Arm')
    ax.legend(loc='upper left')

ani = FuncAnimation(fig, update, frames=len(df), interval=100)
ani.save("simulation.gif", writer='pillow', fps=12)
print("Da xuat thanh cong file simulation.gif!")
