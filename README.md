# Agentic AI for PID Tuning (Autonomous UAV Target Pursuit)

This repository implements an adaptive, agent-based PID tuning system for autonomous UAV pursuit of dynamic targets. The system runs on a **Software-In-The-Loop (SITL)** simulation framework using **PX4 / ArduPilot Autopilot**, **MAVROS**, and **ROS2**, visualized through a custom OpenGL renderer (`Grabber GL`) and a Flask-based web control interface.

---

## 1. System Architecture

The project consists of three main modules:
1. **Perception**: Extracting visual error vector ($e_{hor}, e_{ver}, e_{fwd}$) in camera coordinates from 3D target projections or YOLO detection bounding boxes.
2. **Control Loop**: A PID tracking controller (`PID_Follow`) computing velocity command vectors to close target alignment errors.
3. **Adaptive Tuning Agent**: A sliding-window monitoring agent (`PID_Tuner`) that analyzes control dynamics (oscillations, settling times, escape vectors) and adaptively adjusts gains ($K_p, K_d, \alpha\text{-filter}$) in real-time.

```
                   +------------------------+
                   |  Moving Target (SITL)  |
                   +-----------+------------+
                               |
                               v (Visual feed / bounding boxes)
                   +-----------+------------+
                   |    Perception Block    |
                   +-----------+------------+
                               | (Visual Error: hor, ver, fwd)
                               v
+------------------+       +---+--------------------+
|  Adaptive Tuner  | ----> |   PID Controller       |
|  (Tuning Agent)  |  Gains|   (Velocity Command)   |
+------------------+       +---+--------------------+
                               |
                               v (Linear & Angular Velocities)
                   +-----------+------------+
                   |   PX4 SITL / MAVROS    |
                   +------------------------+
```

---

## 2. Setup and Execution

### Prerequisites
- Docker (for SITL execution environment)
- Python 3.10+ virtual environment

### Running Experiments
To build the SITL environment and execute a benchmark experiment run:
```bash
# 1. Run the simulator setup and experiment orchestrator
./run_experiment.sh
```
This runs the target pursuit task (e.g., following a target traversing a figure-8 or clover path) and logs the output in `shared_runs/<exp_id>/`.

---

## 3. Scientific Data Analysis & Plotting

The repository contains a unified utility to process experiment metrics, print diagnostics, and generate figures:

### Running Analysis & Plotting
To analyze experiment runs, navigate to the `src/` directory and execute `utils_experiment_analysis.py`:

```bash
cd src/

# 1. Print detailed summary, lap metrics, and generate a vertical oscillations plot (default):
python utils_experiment_analysis.py ../shared_runs/

# 2. Print summary, lap metrics, and generate scientific plots (3D trajectory, tracking error, PID evolution):
python utils_experiment_analysis.py ../shared_runs/ --scientific

# 3. Generate outer-loop convergence plots across all experiments:
python utils_experiment_analysis.py ../shared_runs/ --convergence

# 4. Perform all analyses and generate all plots:
python utils_experiment_analysis.py ../shared_runs/ --all
```

The generated figures will be saved in the respective run folder in both **PDF** (vector graphics format for LaTeX) and **PNG** formats.

---

## 4. LaTeX Paper / Academic Guidelines

For details on preparing your manuscript for the **IEEE CSIT Conference**, see the [CSIT Readiness Assessment](file:///C:/Users/acer/.gemini/antigravity/brain/ea563b42-1b3a-4bf2-8d44-e6c4e2ef0cbb/csit_readiness_assessment.md) in the artifacts folder. It includes sections on:
- Mathematical formulations of error metrics.
- Benchmark targets (comparing against classical fixed-gain PID and standard adaptive control).
- Necessary sensitivity analyses (wind disturbance models, speed sweeps, and perception noise).