import os
import pandas as pd
import numpy as np

runs_dir = '/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs'
folders = sorted([d for d in os.listdir(runs_dir) if d.isdigit()], key=int)

results = []

for folder in folders:
    path = os.path.join(runs_dir, folder)
    track_path = os.path.join(path, 'df_track2.csv')
    int_path = os.path.join(path, 'df_PID_int.csv')
    
    if os.path.isfile(track_path) and os.path.isfile(int_path):
        try:
            df_track = pd.read_csv(track_path)
            df_int = pd.read_csv(int_path)
            
            df = pd.merge(df_track, df_int[['frame_id', 'lap_id']], on='frame_id', how='left')
            df_lap = df[(df.lap_id > 0) & (df.x_trg != 0.0) & (df.y_trg != 0.0)].copy()
            
            if len(df_lap) > 200:
                dx = df_lap['x'] - df_lap['x_trg']
                dy = df_lap['y'] - df_lap['y_trg']
                dist_xy = np.sqrt(dx**2 + dy**2)
                
                # Desired horizontal distance is ~10.4m
                e_horiz = dist_xy - 10.4
                e_z = df_lap['z'] - df_lap['z_trg'] - 6.0
                
                rmse_horiz = np.sqrt(np.mean(e_horiz**2))
                rmse_z = np.sqrt(np.mean(e_z**2))
                
                # Also calculate raw RMSE along X and Y to compare
                rmse_x_raw = np.sqrt(np.mean(dx**2))
                rmse_y_raw = np.sqrt(np.mean(dy**2))
                
                results.append({
                    'run_id': int(folder),
                    'rmse_horiz': rmse_horiz,
                    'rmse_z': rmse_z,
                    'rmse_x_raw': rmse_x_raw,
                    'rmse_y_raw': rmse_y_raw,
                    'count': len(df_lap)
                })
        except Exception as e:
            pass

df_res = pd.DataFrame(results)
print(df_res.to_string(index=False))
