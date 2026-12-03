# Nicole’s Robotics World — Version 0.7 development

A separate static Three.js development version based on Version 0.6. Original repositories were not modified. The cute mascot, eight destinations, cloud-free island, intro camera, movement, map, day/night toggle, overview, zoom, discovery persistence, touch controls, exhibitions, quick portfolio and standalone text portfolio are retained.

## Run

```sh
cd robotics-world-v07
python3 -m http.server 8007
```

Open http://localhost:8007. Use an HTTP server; ES modules and workers do not run reliably from `file://` URLs. Three.js is bundled locally; the site requires no backend, API keys, model service, npm install or external CDN. Project/source links open external sites only when clicked.

## What to try

| Destination | New source-based computation | Preserved demo |
|---|---|---|
| 1 · Robot Garage | No SIMBA controller source available | Trot, pace, walk and stride/frequency controls |
| 2 · Surgical Lab | Separate youBot kinematics bench: five joint controls and forward/sideways/rotating wheel odometry | Planar two-link IK |
| 3 · Exploration Zone | ICP scan registration: translations, rotation, iteration budget, worker execution, estimated transform and residual | LiDAR ray scanning, movement, pause and point-cloud clearing |
| 4 · Navigation Arena | Original 26-neighbor Weighted A* port; separate P tracking bench with four trajectories, controls and stage-cost diagnostic | Editable voxel layers and classic 2D search |
| 5 · AI Training Center | Arc-length path resampling from diffusion planner postprocessing; click floor to add points | Existing walking-hand and diffusion exhibitions |
| 6–8 | Existing hardware, about and contact exhibitions | Existing navigation and content |

Drag the original demo views to orbit. New diagnostic benches use fixed cameras; the path bench accepts floor clicks. Read each bench’s source link and description for exactly which algorithm is running. Controls use meters, radians and seconds unless labeled otherwise. ICP inputs are synthetic; registration may settle at a local minimum, as in the source algorithm.

## Implementation scope

See [SOURCE_MAP.md](SOURCE_MAP.md) for pinned source revisions and port differences. The original local folder was inspected initially, then the Mac workspace became unavailable. Ports use public GitHub source snapshots, not unpushed local changes. These snapshots are bundled in `reference-source/` for review and numerical fixture regeneration.

This version does **not** execute SIMBA MPC/WBC, dVRK surgical control, full GTSAM SLAM, stereo EKF SLAM, nonlinear CasADi MPC, generalized policy iteration, trained diffusion inference, or walking-hand reinforcement learning. Those exhibitions remain portfolio content. The youBot bench is explicitly separate from the surgical robot. Existing profile fields and project metrics remain the v0.6 drafts.

## GitHub Pages

1. Extract the archive and upload the **contents** of `robotics-world-v07/` to a separate development repository or branch.
2. In repository Settings → Pages, choose Deploy from a branch, the development branch and `/(root)`.
3. Keep `vendor/`, `robotics/`, and `.nojekyll` alongside `index.html`. All application assets and worker paths are relative, so a project URL such as `https://nicole880906.github.io/robotics-world-dev/` works.

No build step or server runtime is needed on GitHub Pages. No publishing or changes to the existing site were performed. `reference-source/` and `tests/` may be omitted from the published site after review; retain `SOURCE_MAP.md` and third-party license notices.

## Verification

```sh
node --test tests/algorithms.test.mjs
```

This uses bundled fixtures, requires Node.js 18+, and needs no npm dependencies. To regenerate fixtures from original Python sources, install NumPy and SciPy, then run `python3 tests/make-fixtures.py`. Python source fixtures use a test-only pqdict substitute; equal-priority expansions are not claimed to match every pqdict release.

For browser checks, install Playwright and its Chromium browser, then run:

```sh
node tests/browser.test.cjs
```

Set `CHROMIUM_EXECUTABLE` if using an existing Chromium executable. The browser check serves a project subpath and blocks external requests. Validation details are recorded in `VALIDATION.md`.

## Version 0.7.6
The visible demos are the non-interactive quadruped locomotion animation, ICP scan registration and 3D Weighted A*. Removed the educational LiDAR scanning, path resampling, trajectory tracking and classic 2D planning panels from the visitor experience. Existing algorithm modules remain available in the source tree. Hardware Workshop includes both Edge AI and FPGA accelerator design. Repository links use the label GitHub.
