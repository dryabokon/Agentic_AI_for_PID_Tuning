import pandas as pd
df_track = pd.read_csv('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/146/df_track2.csv')
df_int = pd.read_csv('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/146/df_PID_int.csv')
df = pd.merge(df_track, df_int[['frame_id', 'lap_id']], on='frame_id', how='left')
df_lap = df[df.lap_id == 2].copy()

print("Drone X mean:", df_lap['x'].mean(), "Target X mean:", df_lap['x_trg'].mean())
print("Drone Y mean:", df_lap['y'].mean(), "Target Y mean:", df_lap['y_trg'].mean())
print("Drone Z mean:", df_lap['z'].mean(), "Target Z mean:", df_lap['z_trg'].mean())
