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
                # Take only the last 30% of frames in the lap to represent steady state
                n_steady = int(len(df_lap) * 0.3)
                df_steady = df_lap.tail(n_steady)
                
                e_x = df_steady['x'] - df_steady['x_trg']
                e_y = df_steady['y'] - df_steady['y_trg']
                e_z = df_steady['z'] - df_steady['z_trg'] - 6.0
                
                rmse_x = np.sqrt(np.mean(e_x**2))
                rmse_y = np.sqrt(np.mean(e_y**2))
                rmse_z = np.sqrt(np.mean(e_z**2))
                
                results.append({
                    'run_id': int(folder),
                    'rmse_x': rmse_x,
                    'rmse_y': rmse_y,
                    'rmse_z': rmse_z
                })
        except Exception as e:
            pass

df_res = pd.DataFrame(results)
print("Steady State (last 30% of frames) RMSE:")
print(df_res.to_string(index=False))
