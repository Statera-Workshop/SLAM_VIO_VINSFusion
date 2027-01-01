# SLAM_VIO_VINSFusion

**PAI-SG Phase 11 `VINS-Fusion` - first-pass (S) check passed: it runs and does better than a simple reference on simple data**

Part of the Physical AI Spider Grid (PAI-SG) of the Statera Working Group. **S level**: one fixed setting, no tuning, judged on seed 777, small controlled data. It is not a benchmark and not evidence for a robot, a Jetson or a driving stack.

## Status

| item | function (Taxonomy) | learning paradigm | evidence_level | S verdict (seed 777) | value (seed 777) | seeds passed |
|---|---|---|---|---|---|---|
| VINS-Fusion | `state_spatial.localization_odometry` | non_learning | not_applicable | pass | 0.974 | 5 / 5 |

## Method

A stereo-inertial sliding window gives the local path, a pose graph fuses it with noisy GPS positions and finds the transform between both frames. Reference: an estimator that never moves; minimum 0.90 (position error below 10 % of the size of the path).

Paper: Qin et al., A general optimization-based framework for global pose estimation with multiple sensors, arXiv 1901.03642, 2019

### Step by step

```text
VINS-Fusion - optimisation-based odometry with several sensors (Qin et al., "A general optimization-based framework for local odometry
estimation with multiple sensors" and "... for global pose estimation with multiple sensors", 2019).

Two layers:
  LOCAL   the sliding window of VINS-Mono, here with a stereo camera: smooth and precise over seconds, but it drifts slowly.
  GLOBAL  a pose graph over the whole path. Edges between neighbours come from the local layer, GPS positions pull single poses to their
          place in the world. GPS is noisy but does not drift. The result also gives the transform from the local to the global frame.
```

Read `code/slam_vinsfusion.py` from top to bottom: the functions follow these steps. `code/slam_core.py` holds the common tools (rotations, projection, bundle adjustment, simulated room); `code/slam_run.py` only computes the score.

## Results

Data: simulated IMU (200 Hz, noise and bias) and noisy image points of landmarks (10 Hz, 2 % wrong matches), path of about 60 m; the estimator starts close to the true pose and velocity; noisy GPS positions.

Value: 1 - ATE / ATE of the reference; ATE = RMS position error after alignment.

| seed | run | value | reference | minimum | loss first 10 % -> last 10 % | S verdict |
|---|---|---|---|---|---|---|
| 777 | `cpu_sl_vinsfusion` | 0.974 | 0.000 | 0.900 | - | pass |
| 778 | `cpu_sl_vinsfusion_s778` | 0.974 | 0.000 | 0.900 | - | pass |
| 779 | `cpu_sl_vinsfusion_s779` | 0.978 | 0.000 | 0.900 | - | pass |
| 780 | `cpu_sl_vinsfusion_s780` | 0.985 | 0.000 | 0.900 | - | pass |
| 781 | `cpu_sl_vinsfusion_s781` | 0.979 | 0.000 | 0.900 | - | pass |

All 5 finished seeds: mean 0.978, range 0.974 - 0.985 (failed runs included).

![true and estimated path, seed 777](trajectory.png)

<details><summary>Details of the seed-777 run</summary>

| key | value |
|---|---|
| ate_m | 0.0908 |
| ate_reference_m | 3.5432 |
| reference | still |
| path_points | 401 |
| seconds_per_run | 106.8 |
| gps_fixes | 41 |
| error_local_layer_aligned_m | 0.0411 |
| global_error_after_fusion_m | 0.1851 |
| gps_only_error_m | 2.2226 |
| ate_imu_only_m | 36.8979 |
| peak_vram_gb | 0.0 |

</details>

This is a compact re-implementation written to UNDERSTAND the algorithm, not the official code. It was tested only on simulated data with known ground truth; nothing here says how the official system performs on real sequences, and the speed is that of a study file in Python. The code was written and debugged with the simulated seeds 777-779, so a pass on them shows that the implementation works; seeds 780 and 781 were not used during development.

S rule: completed, finite output, the repeated run gives the same result, value >= minimum (fixed before the run). Nothing is trained.

## Weights

No weights are released: the algorithm has none.

## Reproduce

```bash
export P2_ROOT=$PWD/work && mkdir -p $P2_ROOT/datasets   # put the data named above in $P2_ROOT/datasets
cd code
P2_SEED=777 python slam_run.py --model vinsfusion --name cpu_sl_vinsfusion
python s_table.py
```

Environment: RTX 4070 Laptop 8 GB, Ubuntu, PyTorch 2.5.1 + CUDA 12.4. Code license: MIT.
