import pandas as pd
df_ext = pd.read_csv('/mnt/d/source/digits/Agentic_AI_for_PID_Tuning/shared_runs/137/df_PID_ext.csv')
print("Run 137 stats:")
print("  Total rows:", len(df_ext))
print("  Mean target_distance_m:", df_ext['target_distance_m'].mean() if 'target_distance_m' in df_ext.columns else "No target_distance_m")
print("  is_escape value counts:\n", df_ext['is_escape'].value_counts() if 'is_escape' in df_ext.columns else "No is_escape")
print("  party value counts:\n", df_ext['party'].value_counts() if 'party' in df_ext.columns else "No party")
