import utils_experiment_analysis
A = utils_experiment_analysis.ExperimentAnalyzer('shared_runs')
df = A.list_runs()
cols = ['experiment', 'circuit_target', 'v_max_target', 'v_max', 'intercept_complete', 'duration_sec']
cols = [c for c in cols if c in df.columns]
print(df[cols].to_string(index=False))
