import os
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.cm as cm

runs_dir = '/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs'
folders = sorted([d for d in os.listdir(runs_dir) if d.isdigit()], key=int)

results = []

for folder in folders:
    path = os.path.join(runs_dir, folder)
    track_path = os.path.join(path, 'df_track2.csv')
    int_path = os.path.join(path, 'df_PID_int.csv')
    ext_path = os.path.join(path, 'df_PID_ext.csv')
    
    if os.path.isfile(track_path) and os.path.isfile(int_path) and os.path.isfile(ext_path):
        try:
            df_track = pd.read_csv(track_path)
            df_int = pd.read_csv(int_path)
            df_ext = pd.read_csv(ext_path)
            
            df = pd.merge(df_track, df_int[['frame_id', 'lap_id']], on='frame_id', how='left')
            df_lap = df[(df.lap_id > 0) & (df.x_trg != 0.0) & (df.y_trg != 0.0)].copy()
            
            if len(df_lap) > 200:
                e_x = df_lap['x'] - df_lap['x_trg']
                e_y = df_lap['y'] - df_lap['y_trg']
                e_z = df_lap['z'] - df_lap['z_trg'] - 6.0
                
                rmse_x = np.sqrt(np.mean(e_x**2))
                rmse_y = np.sqrt(np.mean(e_y**2))
                rmse_z = np.sqrt(np.mean(e_z**2))
                
                # Determine success rate
                success_rate = 0.0
                if 'party' in df_ext.columns and df_ext['lap_id'].nunique() > 1:
                    success_by_lap = df_ext.groupby('lap_id')['party'].apply(lambda x: (x > 0).any())
                    success_rate = success_by_lap.sum() / df_ext['lap_id'].nunique()
                elif 'intercept_ready_rate' in df_ext.columns:
                    success_rate = float((df_ext['intercept_ready_rate'] >= 1.0).any())
                
                results.append({
                    'run_id': int(folder),
                    'rmse_x': rmse_x,
                    'rmse_y': rmse_y,
                    'rmse_z': rmse_z,
                    'success_rate': success_rate
                })
        except Exception as e:
            pass

df_res = pd.DataFrame(results)

# Create figure
fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True, dpi=300)
plt.style.use('seaborn-v0_8-whitegrid')

iterations = df_res['run_id']
success_pct = df_res['success_rate'] * 100.0

# Define colors for success rates (red for 0%, yellow for 50%, green for 100%)
colors = []
for s in df_res['success_rate']:
    # Gradient: Red (failed) to Green (fully successful)
    colors.append(cm.RdYlGn(s))

# Panel 1: X RMSE
sc1 = axes[0].scatter(iterations, df_res['rmse_x'], c=success_pct, cmap='RdYlGn', edgecolor='black', s=80, zorder=3, vmin=0, vmax=100)
axes[0].plot(iterations, df_res['rmse_x'], color='#ff4757', alpha=0.4, linewidth=1.5, zorder=1)
axes[0].plot(iterations, df_res['rmse_x'].rolling(window=5, min_periods=1, center=True).mean(), color='darkred', linestyle='--', linewidth=2, label='Trend (5-run mean)', zorder=2)
axes[0].set_ylabel('RMSE X (m)', fontsize=11, fontweight='bold')
axes[0].set_title('Longitudinal / Lateral Pursuit Error (X-axis RMSE)', fontsize=12, fontweight='bold')
axes[0].grid(True, linestyle=':', alpha=0.6)
axes[0].legend(loc='upper right')

# Panel 2: Y RMSE
axes[1].scatter(iterations, df_res['rmse_y'], c=success_pct, cmap='RdYlGn', edgecolor='black', s=80, zorder=3, vmin=0, vmax=100)
axes[1].plot(iterations, df_res['rmse_y'], color='#2ed573', alpha=0.4, linewidth=1.5, zorder=1)
axes[1].plot(iterations, df_res['rmse_y'].rolling(window=5, min_periods=1, center=True).mean(), color='darkgreen', linestyle='--', linewidth=2, label='Trend (5-run mean)', zorder=2)
axes[1].set_ylabel('RMSE Y (m)', fontsize=11, fontweight='bold')
axes[1].set_title('Lateral / Longitudinal Pursuit Error (Y-axis RMSE)', fontsize=12, fontweight='bold')
axes[1].grid(True, linestyle=':', alpha=0.6)
axes[1].legend(loc='upper right')

# Panel 3: Z RMSE
axes[2].scatter(iterations, df_res['rmse_z'], c=success_pct, cmap='RdYlGn', edgecolor='black', s=80, zorder=3, vmin=0, vmax=100)
axes[2].plot(iterations, df_res['rmse_z'], color='#1e90ff', alpha=0.4, linewidth=1.5, zorder=1)
axes[2].plot(iterations, df_res['rmse_z'].rolling(window=5, min_periods=1, center=True).mean(), color='darkblue', linestyle='--', linewidth=2, label='Trend (5-run mean)', zorder=2)
axes[2].set_ylabel('RMSE Z (m)', fontsize=11, fontweight='bold')
axes[2].set_xlabel('Outer-Loop Agent Iteration (Experiment ID)', fontsize=12, fontweight='bold')
axes[2].set_title('Altitude Tracking Error (Z-axis RMSE)', fontsize=12, fontweight='bold')
axes[2].grid(True, linestyle=':', alpha=0.6)
axes[2].legend(loc='upper right')

# Add a colorbar for the success rate
cbar_ax = fig.add_axes([0.93, 0.15, 0.02, 0.7])
cbar = fig.colorbar(sc1, cax=cbar_ax)
cbar.set_label('Mission Capture Success Rate (%)', fontsize=12, fontweight='bold')

plt.suptitle('Tracking Error Convergence (RMSE along X, Y, Z axes)', fontsize=16, fontweight='bold', y=0.97)
plt.subplots_adjust(right=0.9)
plt.savefig('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/rmse_convergence_xyz.png', bbox_inches='tight')
plt.savefig('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/rmse_convergence_xyz.pdf', bbox_inches='tight')
print("Saved RMSE convergence plot to: shared_runs/rmse_convergence_xyz.png/pdf")
