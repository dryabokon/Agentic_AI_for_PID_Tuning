import pandas as pd
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

df_track = pd.read_csv('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/146/df_track2.csv')
df_int = pd.read_csv('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/146/df_PID_int.csv')

df = pd.merge(df_track, df_int[['frame_id', 'lap_id']], on='frame_id', how='left')
df_lap = df[df.lap_id == 2].copy()

# Align Z coordinates
drone_z_mean = df_lap['z'].mean()
target_z_mean = df_lap['z_trg'].mean()
z_shift = (drone_z_mean - 6.0) - target_z_mean
df_lap['z_trg_aligned'] = df_lap['z_trg'] + z_shift

fig = plt.figure(figsize=(10, 8), dpi=300)
ax = fig.add_subplot(111, projection='3d')

# Plot single lap with modern colors
ax.plot(df_lap['x_trg'], df_lap['y_trg'], df_lap['z_trg_aligned'], label='Target Path (Moving)', color='#ff4757', linestyle='--', linewidth=2.5)
ax.plot(df_lap['x'], df_lap['y'], df_lap['z'], label='Drone Path (Pursuer)', color='#2f3542', linewidth=2)

ax.scatter(df_lap['x_trg'].iloc[0], df_lap['y_trg'].iloc[0], df_lap['z_trg_aligned'].iloc[0], color='#ff4757', marker='o', s=120, label='Target Start')
ax.scatter(df_lap['x'].iloc[0], df_lap['y'].iloc[0], df_lap['z'].iloc[0], color='#2f3542', marker='^', s=120, label='Drone Start')

ax.set_title('3D Trajectory Pursuit Profile (Lap 2 - Clean View)', fontsize=14, fontweight='bold', pad=20)
ax.set_xlabel('X Coordinate (m)', fontsize=11, labelpad=10)
ax.set_ylabel('Y Coordinate (m)', fontsize=11, labelpad=10)
ax.set_zlabel('Z Coordinate (m)', fontsize=11, labelpad=10)

ax.grid(True, linestyle=':', alpha=0.5)
ax.legend(loc='upper right', fontsize=10)

# Set correct limits enclosing both paths
x_min = min(df_lap['x'].min(), df_lap['x_trg'].min())
x_max = max(df_lap['x'].max(), df_lap['x_trg'].max())
y_min = min(df_lap['y'].min(), df_lap['y_trg'].min())
y_max = max(df_lap['y'].max(), df_lap['y_trg'].max())
z_min = min(df_lap['z'].min(), df_lap['z_trg_aligned'].min())
z_max = max(df_lap['z'].max(), df_lap['z_trg_aligned'].aligned if hasattr(df_lap['z_trg_aligned'], 'aligned') else df_lap['z_trg_aligned'].max())

ax.set_xlim(x_min - 15, x_max + 15)
ax.set_ylim(y_min - 15, y_max + 15)
ax.set_zlim(0, z_max + 10)

# Clean pane colors for publication-ready look
ax.xaxis.set_pane_color((0.98, 0.98, 0.98, 1.0))
ax.yaxis.set_pane_color((0.98, 0.98, 0.98, 1.0))
ax.zaxis.set_pane_color((0.98, 0.98, 0.98, 1.0))

plt.tight_layout()
plt.savefig('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/146/test_trajectory_lap2.png', bbox_inches='tight')
print("Saved clean Lap 2 plot to shared_runs/146/test_trajectory_lap2.png")


