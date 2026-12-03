# Conditional Diffusion for Robot Path Planning

This project generates collision-free robot paths on 2D occupancy maps with a conditional denoising diffusion probabilistic model (DDPM). Given an occupancy grid plus start and goal locations, a U-Net is conditioned on `[occupancy, start_heatmap, goal_heatmap]` and denoises noise into a soft path probability mask. The mask is thresholded, skeletonized, and converted into a single start→goal trajectory. Classical A* with B-spline smoothing provides ground-truth path masks for training and a baseline for comparison. Training supports crash-safe checkpoint resume, and inference can draw multiple diffusion samples until a valid path is found.

📄 **Final report:** [docs/ECE285_FinalReport.pdf](docs/ECE285_FinalReport.pdf)

## File Structure

```text
Conditional-Diffusion-for-Robot-Path-Planning/
├── main.ipynb                  # Full pipeline: maps, train/resume, sample, demos, eval
├── requirements.txt
├── artifacts/                  # Trained weights
│   ├── ddpm_path_latest.pt               # resume / inference checkpoint
│   └── ddpm_path_model_<timestamp>.pt    # dated snapshots (+ .json metadata)
├── scripts/
│   ├── planner.py              # Standalone model + sampling + post-processing (no notebook needed)
│   └── generate_figures.py     # Loads a checkpoint and renders the figures below
├── assets/
│   ├── figures/                # Pipeline figures + results.json (from generate_figures.py)
│   └── gifs/                   # Car animations (from main.ipynb)
└── docs/
    └── ECE285_FinalReport.pdf
```

## Requirements

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Python 3.7+. Main packages: `torch`, `numpy`, `scipy`, `scikit-image`, `matplotlib`, `jupyter`.

## Getting started

### Run inference with the trained weights (no training)

```bash
python scripts/generate_figures.py                     # uses artifacts/ddpm_path_latest.pt
python scripts/generate_figures.py --seed 7 --trials 8 # different maps / more samples
python scripts/generate_figures.py --checkpoint artifacts/ddpm_path_model_20260731-232012.pt
```

This writes the figures and a `results.json` summary to `assets/figures/`. It runs on CPU in about 10–30 s per map.

### Full pipeline in the notebook

1. Open the notebook:

```bash
jupyter notebook main.ipynb
```

(or open `main.ipynb` in VS Code / Cursor)

2. Run cells in order:

| Step | What it does |
|------|----------------|
| **0** | Generate maze maps; A* + B-spline ground-truth paths |
| **1–2** | Build dataset: condition maps → soft path-mask targets |
| **3** | Train or resume the conditional DDPM |
| **4–7** | Sample path mask(s) → threshold → skeletonize → extract path |
| **Demo** | Animate A* vs diffusion (GIFs saved to `assets/gifs/`) |
| **8** | Evaluate connectivity, collisions, path quality |

3. Useful notebook settings:

| Setting | Role |
|---------|------|
| `MAP_NUM` | Number of generated training maps |
| `n_epochs` | Training epochs |
| `CHECKPOINT_EVERY` | Save interval for crash-safe resume (default 50) |
| `N_SAMPLE_TRIALS` | Diffusion samples to try per map at inference |
| `TRAIN_FROM_SCRATCH` | Set `True` to ignore existing checkpoints |

If training is interrupted, re-run the setup cells and Step 3b. Training resumes from `artifacts/ddpm_path_latest.pt` when present; otherwise it falls back to the newest `artifacts/ddpm_path_model_*.pt` snapshot.

## Results

All figures below come from `artifacts/ddpm_path_latest.pt` via `scripts/generate_figures.py` (seed 0). Start is the green circle and goal is the red ✕.

### Inference pipeline: probability mask → binary mask → skeleton → final path

**Maze (training distribution)**

![Maze pipeline](assets/figures/maze_pipeline.png)

**Unseen maze**

![Unseen maze pipeline](assets/figures/unseen_pipeline.png)

**Unseen maze + 15×15 center wall**

![Center wall pipeline](assets/figures/center_wall_pipeline.png)

Detailed 8-panel breakdowns (condition heatmaps, soft-closed mask, raw extracted path) are in [`assets/figures/*_detailed.png`](assets/figures/).

### A* vs. diffusion

![A* vs diffusion](assets/figures/astar_vs_diffusion.png)

| Scenario | Path found | Samples used | Threshold | Diffusion length (px) | A* length (px) | Endpoint error (px) |
|---|---|---|---|---|---|---|
| Maze (training distribution) | ✅ | 2 / 8 | 0.20 | 122.1 | 124.2 | 0 / 0 |
| Unseen maze | ✅ | 3 / 8 | 0.60 | 101.5 | 114.2 | 0 / 0 |
| Unseen + center wall | ✅ | 5 / 8 | 0.15 | 116.0 | 114.6 | 0 / 0 |

A* runs on a 4-connected grid, while the diffusion path is extracted from an 8-connected skeleton and smoothed. That is why the diffusion path can come out shorter than the A* baseline.

### Animations

**A* demo (training map)**

![A* car demo](assets/gifs/a_str_demo.gif)

**Diffusion path on Map_0**

![Diffusion red car](assets/gifs/red_car_Map0_diffusion.gif)

**A* vs diffusion (training map)**

![A* vs diffusion comparison](assets/gifs/comparison_astar_vs_diffusion_smart.gif)

**A* vs diffusion (unseen map)**

![Unseen map comparison](assets/gifs/unseen_map_astar_vs_diffusion.gif)

**A* vs diffusion (center obstacle)**

![Center wall comparison](assets/gifs/center_wall_astar_vs_diffusion.gif)
