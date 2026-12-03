# Source map — Version 0.7 development

Version 0.6 was recovered from `nicoles-robotics-world-v06.zip`. The local Mac became unavailable during inspection. These ports use the public repositories at the exact revisions below, retrieved December 1, 2026 (America/Los_Angeles). They do not include unpushed local changes. Original project repositories and the v0.6 archive were not modified.

| Browser module | Original implementation | Preserved behavior | Browser adaptation |
|---|---|---|---|
| `robotics/planning.mjs` | Weighted A*: `code/astar.py`, `environment.py`, `collision_check.py` | 26 neighbors, Euclidean costs/heuristic, weighted priority, closed set, segment–AABB collision, 0.5 m neighbor spacing | Binary heap instead of pqdict; stale entries skipped. UI converts integer voxel indices to meters and requires exact goal instead of source 0.5 m tolerance; standalone search retains source tolerance. Obstacle boxes match rendered widths. Full fresh search after edits; incremental `retarget` is not ported. Equal-priority ordering can change expansions/path. |
| `robotics/registration.mjs` | LiDAR SLAM: `code/icp.py` | nearest-neighbor matching, proper 2D Kabsch, mean-distance convergence, composed rigid transforms | Closed-form SO(2) solution replaces SVD; exhaustive nearest neighbor replaces KDTree for bounded synthetic scans. Worker execution with synchronous fallback. No GTSAM graph or full SLAM dataset pipeline. |
| `robotics/youbot.mjs` | youBot: `StateToTwe.m`, `NextState.m` | five body screw axes, robot dimensions, body FK, wheel odometry and joint integration | Homogeneous screw exponentials replace Modern Robotics MATLAB dependency. Source `max_speed` argument was unused; UI limits wheel input. Joint-center links are schematic. Full `FeedbackControl.m`, grasping and screw-trajectory task are not executed. |
| `robotics/control.mjs` | Trajectory tracking: `code/p_controller.py`, `trajectories.py`, `utils.py`, stage-cost formula in `mpc.py` | gain laws, saturation, angle wrap, four reference curves, noiseless sinc unicycle propagation, dt=0.5 s, stage cost | Noise disabled explicitly; accelerated playback. Cost is a diagnostic. No CasADi/IPOPT nonlinear solver or policy iteration runs here. |
| `robotics/path.mjs` | Conditional diffusion planner: `scripts/planner.py::resample_path` | cumulative arc length, uniform interpolation, endpoint preservation, degenerate paths | Arrays replace NumPy. Manual path input; no trained U-Net, PyTorch checkpoint, learned prediction or obstacle certification. |

## Exact revisions

- [Conditional-Diffusion-for-Robot-Path-Planning](https://github.com/Nicole880906/Conditional-Diffusion-for-Robot-Path-Planning/tree/183c2bfc7cfc390d548c22afe145c4e8212f2237): `183c2bfc7cfc390d548c22afe145c4e8212f2237`
- [LiDAR-based-SLAM](https://github.com/Nicole880906/LiDAR-based-SLAM/tree/ec8b348d3e226b2cef06547587eb9fc2cfc4ebaa): `ec8b348d3e226b2cef06547587eb9fc2cfc4ebaa`
- [MPC_and_PI_Control_for_Trajectory_Tracking](https://github.com/Nicole880906/MPC_and_PI_Control_for_Trajectory_Tracking/tree/732d9b3e9936523f9fec7d6f6a6a5f6c84ff526a): `732d9b3e9936523f9fec7d6f6a6a5f6c84ff526a`
- [Weighted_Astar_Dynamic_3D_Maps](https://github.com/Nicole880906/Weighted_Astar_Dynamic_3D_Maps/tree/fdcf4c5accf875c56ecf507961ef5878e3f0b931): `fdcf4c5accf875c56ecf507961ef5878e3f0b931`
- [youBot_Pick_and_Place](https://github.com/Nicole880906/youBot_Pick_and_Place/tree/3a1a23d8fa41fc5677f0dc355b1e5a577d4ba22d): `3a1a23d8fa41fc5677f0dc355b1e5a577d4ba22d`

## Bundled reference code

`reference-source/` contains unchanged source snapshots used for the ports and verification, including supporting files inspected for context. Not every bundled file is executed by the browser. No datasets, credentials, model weights, or original `.git` directories are included. Numerical fixtures use the original Python ICP, P controller, trajectories and Weighted A*; FK is independently evaluated using SciPy matrix exponentials from the MATLAB constants. A minimal test-only pqdict substitute is used to regenerate Python search fixtures.

## Preserved illustrative demos

The existing quadruped gait, planar IK, LiDAR ray casting and classic 2D planner remain available. The gait is not a port of proprietary SIMBA MPC/WBC. The planar arm is not dVRK. Ray casting is not SLAM. Existing exhibition metrics remain v0.6 content and are not browser benchmarks. Stereo visual-inertial code was inspected but is not integrated in v0.7.

## Third-party code

Three.js 0.170.0 is vendored from its pinned distribution, including RoundedBoxGeometry and its MIT license at `vendor/three/LICENSE`. No CDN requests are required for the application. Original reference snapshots retain their source content; the owner should retain applicable upstream license notices when publishing modified work.
