"""Standalone inference code for the conditional-diffusion path planner.

Mirrors the model / sampling / post-processing cells of ``main.ipynb`` so the
trained checkpoint in ``artifacts/`` can be used without running the notebook.
"""
import heapq
import os
import random

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from scipy.interpolate import splprep, splev
from scipy.ndimage import (
    label, binary_closing, binary_dilation, gaussian_filter, distance_transform_edt,
)
from scipy.sparse.csgraph import minimum_spanning_tree
from skimage.morphology import skeletonize

# ---------------------------------------------------------------------------
# Config (same values as the notebook)
# ---------------------------------------------------------------------------
IMG_SIZE = 64
START_GOAL_SIGMA = 1.5
PATH_SIGMA = 1.5
PATH_LENGTH = 256
N_SAMPLE_TRIALS = 8

N_STEPS = 100
TIME_EMBED_DIM = 128
DEVICE = torch.device('cuda' if torch.cuda.is_available() else 'cpu')

THRESHOLD = 0.45
THR_CANDIDATES = np.arange(0.15, 0.61, 0.05)
USE_LARGEST_CC = False

SOFT_CLOSE_SIGMA = 1.0
SOFT_CLOSE_WEIGHT = 0.55
POSTPROC_ENDPOINT_SEED_RADIUS = 2
ENDPOINT_SEED_RADIUS = 2
ENDPOINT_SEED_VALUE = 1.0
ENDPOINT_DISK_RADIUS = 2

SKELETON_PRE_CLOSING = 1
SKELETON_PRE_DILATION = 0
SKELETON_SNAP_MAX = 6.0
DISTFIELD_BASE_THR = 0.25

MST_BRIDGE_RADIUS = 10.0
BRIDGE_PROB_PENALTY = 2.5
BRIDGE_LENGTH_PENALTY = 0.35

SNAKE_REFINE_STEPS = 12
SNAKE_ALPHA = 0.10
SNAKE_BETA = 0.05

CONNECTIVITY_STEPS = 24
CONNECT_GUIDE_SCALE = 0.08
CONNECT_GUIDE_STEPS = 16
CONNECT_GUIDE_TEMP = 0.35

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CHECKPOINT = os.path.join(REPO_ROOT, 'artifacts', 'ddpm_path_latest.pt')


def seed_everything(seed):
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


# ---------------------------------------------------------------------------
# Maps, A*, B-spline
# ---------------------------------------------------------------------------
def bspline_smooth_path(a_star_path, s=0.0, k=3, num_points=100):
    path = np.array(a_star_path)
    tck, _ = splprep([path[:, 0], path[:, 1]], s=s, k=k)
    x_smooth, y_smooth = splev(np.linspace(0, 1, num_points), tck)
    return np.vstack((x_smooth, y_smooth)).T


def generate_map(size=64, multiplier=1, loop_prob=0.3):
    if multiplier == 1:
        effective_size = size - 1
    else:
        effective_size = size // multiplier
        if effective_size % 2 == 0:
            effective_size -= 1

    skeleton = np.ones((effective_size, effective_size))
    stack = [(1, 1)]
    skeleton[1, 1] = 0
    visited = {(1, 1)}
    while stack:
        x, y = stack[-1]
        neighbors = []
        for dx, dy in [(0, -2), (0, 2), (-2, 0), (2, 0)]:
            nx, ny = x + dx, y + dy
            if 0 < nx < effective_size - 1 and 0 < ny < effective_size - 1 and (nx, ny) not in visited:
                neighbors.append((nx, ny, x + dx // 2, y + dy // 2))
        if neighbors:
            nx, ny, wx, wy = random.choice(neighbors)
            skeleton[ny, nx] = 0
            skeleton[wy, wx] = 0
            visited.add((nx, ny))
            stack.append((nx, ny))
        else:
            stack.pop()

    for y in range(1, effective_size - 1):
        for x in range(1, effective_size - 1):
            if skeleton[y, x] == 1:
                if (skeleton[y, x - 1] == 0 and skeleton[y, x + 1] == 0) or \
                   (skeleton[y - 1, x] == 0 and skeleton[y + 1, x] == 0):
                    if random.random() < loop_prob:
                        skeleton[y, x] = 0

    final_grid = np.ones((size, size))
    for r in range(effective_size):
        for c in range(effective_size):
            if skeleton[r, c] == 0:
                final_grid[r * multiplier:(r + 1) * multiplier, c * multiplier:(c + 1) * multiplier] = 0

    start = (multiplier, multiplier)
    goal = ((effective_size - 2) * multiplier, (effective_size - 2) * multiplier)
    return final_grid, start, goal


def a_star(grid, start, goal):
    size = grid.shape[0]
    close_set, came_from = set(), {}
    gscore = {start: 0}
    oheap = [(np.linalg.norm(np.array(start) - np.array(goal)), start)]
    while oheap:
        current = heapq.heappop(oheap)[1]
        if current == goal:
            data = []
            while current in came_from:
                data.append(current)
                current = came_from[current]
            return data[::-1]
        close_set.add(current)
        for i, j in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
            neighbor = current[0] + i, current[1] + j
            tentative = gscore[current] + 1.0
            if not (0 <= neighbor[0] < size and 0 <= neighbor[1] < size):
                continue
            if grid[neighbor[0], neighbor[1]] == 1:
                continue
            if neighbor in close_set and tentative >= gscore.get(neighbor, 0):
                continue
            if tentative < gscore.get(neighbor, 0) or neighbor not in [n[1] for n in oheap]:
                came_from[neighbor] = current
                gscore[neighbor] = tentative
                f = tentative + np.linalg.norm(np.array(neighbor) - np.array(goal))
                heapq.heappush(oheap, (f, neighbor))
    return None


def gaussian_heatmap(map_size, center, sigma=START_GOAL_SIGMA):
    h, w = map_size
    yy, xx = np.meshgrid(np.arange(h, dtype=np.float32), np.arange(w, dtype=np.float32), indexing='ij')
    cy, cx = float(center[0]), float(center[1])
    return np.exp(-((yy - cy) ** 2 + (xx - cx) ** 2) / (2.0 * sigma * sigma)).astype(np.float32)


def build_condition(grid, start, goal):
    """[1, 3, H, W] tensor: occupancy, start heatmap, goal heatmap."""
    cond = np.stack([
        grid.astype(np.float32),
        gaussian_heatmap(grid.shape, start),
        gaussian_heatmap(grid.shape, goal),
    ], axis=0).astype(np.float32)
    return torch.from_numpy(cond).unsqueeze(0)


# ---------------------------------------------------------------------------
# Model + DDPM schedule
# ---------------------------------------------------------------------------
betas = torch.linspace(1e-4, 2e-2, N_STEPS, dtype=torch.float32, device=DEVICE)
alphas = 1.0 - betas
alphas_cumprod = torch.cumprod(alphas, dim=0)
alphas_cumprod_prev = F.pad(alphas_cumprod[:-1], (1, 0), value=1.0)
sqrt_one_minus_alphas_cumprod = torch.sqrt(1.0 - alphas_cumprod)
sqrt_recip_alphas = torch.sqrt(1.0 / alphas)
posterior_variance = betas * (1.0 - alphas_cumprod_prev) / (1.0 - alphas_cumprod)


def gather_by_timestep(schedule, t, x_shape):
    return schedule.gather(0, t).view(-1, *([1] * (len(x_shape) - 1)))


def sinusoidal_time_embedding(t, dim):
    half = dim // 2
    exponent = -np.log(10000.0) / max(half - 1, 1)
    freqs = torch.exp(torch.arange(half, device=t.device, dtype=torch.float32) * exponent)
    args = t.float().unsqueeze(1) * freqs.unsqueeze(0)
    emb = torch.cat([torch.sin(args), torch.cos(args)], dim=1)
    if dim % 2 == 1:
        emb = F.pad(emb, (0, 1))
    return emb


def choose_groupnorm_groups(num_channels, max_groups=8):
    for g in range(max_groups, 0, -1):
        if num_channels % g == 0:
            return g
    return 1


class ResBlock2D(nn.Module):
    def __init__(self, in_ch, out_ch, time_dim):
        super().__init__()
        self.conv1 = nn.Conv2d(in_ch, out_ch, 3, padding=1)
        self.norm1 = nn.GroupNorm(choose_groupnorm_groups(out_ch), out_ch)
        self.conv2 = nn.Conv2d(out_ch, out_ch, 3, padding=1)
        self.norm2 = nn.GroupNorm(choose_groupnorm_groups(out_ch), out_ch)
        self.act = nn.Mish()
        self.time_proj = nn.Linear(time_dim, out_ch)
        self.res_conv = nn.Conv2d(in_ch, out_ch, 1) if in_ch != out_ch else nn.Identity()

    def forward(self, x, t_emb):
        h = self.act(self.norm1(self.conv1(x)) + self.time_proj(t_emb)[:, :, None, None])
        h = self.act(self.norm2(self.conv2(h)))
        return h + self.res_conv(x)


class PathUNet2D(nn.Module):
    def __init__(self, time_embed_dim=TIME_EMBED_DIM):
        super().__init__()
        self.time_embed_dim = time_embed_dim
        self.time_mlp = nn.Sequential(nn.Linear(time_embed_dim, 128), nn.Mish(), nn.Linear(128, 128))
        self.in_block = ResBlock2D(4, 64, 128)
        self.down1 = nn.Conv2d(64, 64, 4, stride=2, padding=1)
        self.down_block = ResBlock2D(64, 128, 128)
        self.down2 = nn.Conv2d(128, 128, 4, stride=2, padding=1)
        self.mid_block = ResBlock2D(128, 128, 128)
        self.up2 = nn.ConvTranspose2d(128, 128, 4, stride=2, padding=1)
        self.up_block2 = ResBlock2D(256, 64, 128)
        self.up1 = nn.ConvTranspose2d(64, 64, 4, stride=2, padding=1)
        self.up_block1 = ResBlock2D(128, 64, 128)
        self.out_conv = nn.Conv2d(64, 1, 1)

    def forward(self, noisy_path, t, condition):
        x = torch.cat([noisy_path, condition], dim=1)
        t_emb = self.time_mlp(sinusoidal_time_embedding(t, self.time_embed_dim))
        h1 = self.in_block(x, t_emb)
        h2 = self.down_block(self.down1(h1), t_emb)
        mid = self.mid_block(self.down2(h2), t_emb)
        u2 = self.up_block2(torch.cat([self.up2(mid), h2], dim=1), t_emb)
        u1 = self.up_block1(torch.cat([self.up1(u2), h1], dim=1), t_emb)
        return self.out_conv(u1)


def load_model(checkpoint_path=DEFAULT_CHECKPOINT):
    model = PathUNet2D().to(DEVICE)
    ckpt = torch.load(checkpoint_path, map_location=DEVICE)
    state = ckpt['model_state_dict'] if isinstance(ckpt, dict) and 'model_state_dict' in ckpt else ckpt
    if any(k.endswith('.skip.weight') for k in state):
        state = {k.replace('.skip.', '.res_conv.'): v for k, v in state.items()}
    model.load_state_dict(state, strict=True)
    model.eval()
    return model


# ---------------------------------------------------------------------------
# Sampling (reverse diffusion + connectivity guidance)
# ---------------------------------------------------------------------------
def torch_disk_mask(h, w, center_rc, radius, device):
    rr = torch.arange(h, device=device).view(h, 1)
    cc = torch.arange(w, device=device).view(1, w)
    return (((rr - int(center_rc[0])) ** 2 + (cc - int(center_rc[1])) ** 2) <= radius ** 2).float()


def endpoint_seed_mask_from_condition(condition, radius=2):
    b, _, h, w = condition.shape
    s_idx = torch.argmax(condition[:, 1].reshape(b, -1), dim=1)
    g_idx = torch.argmax(condition[:, 2].reshape(b, -1), dim=1)
    seed = torch.zeros((b, 1, h, w), dtype=torch.float32, device=condition.device)
    for i in range(b):
        s = torch_disk_mask(h, w, (int(s_idx[i]) // w, int(s_idx[i]) % w), radius, condition.device)
        g = torch_disk_mask(h, w, (int(g_idx[i]) // w, int(g_idx[i]) % w), radius, condition.device)
        seed[i, 0] = torch.max(s, g)
    return seed


def soft_connectivity_loss(path_prob, occupancy, start_heatmap, goal_heatmap, n_steps=24):
    passable = (path_prob * (1.0 - occupancy)).clamp(0.0, 1.0)
    start_seed = (start_heatmap / (start_heatmap.amax(dim=(2, 3), keepdim=True) + 1e-6)).clamp(0.0, 1.0)
    goal_seed = (goal_heatmap / (goal_heatmap.amax(dim=(2, 3), keepdim=True) + 1e-6)).clamp(0.0, 1.0)
    reach_s, reach_g = start_seed, goal_seed
    for _ in range(int(n_steps)):
        reach_s = (F.max_pool2d(reach_s, 3, stride=1, padding=1) * passable).clamp(0.0, 1.0)
        reach_g = (F.max_pool2d(reach_g, 3, stride=1, padding=1) * passable).clamp(0.0, 1.0)
    score = 0.5 * ((reach_s * goal_seed).amax(dim=(1, 2, 3)) + (reach_g * start_seed).amax(dim=(1, 2, 3)))
    return (1.0 - score).mean()


def denoise_step(model, x, t, condition):
    eps = model(x, t, condition)
    beta_t = gather_by_timestep(betas, t, x.shape)
    sqrt_1m = gather_by_timestep(sqrt_one_minus_alphas_cumprod, t, x.shape)
    sqrt_rec = gather_by_timestep(sqrt_recip_alphas, t, x.shape)
    mean = sqrt_rec * (x - (beta_t / sqrt_1m) * eps)
    if t[0].item() == 0:
        return mean
    var = gather_by_timestep(posterior_variance, t, x.shape)
    return mean + torch.sqrt(var) * torch.randn_like(x)


def connectivity_guidance_step(x, t, condition, free_mask, endpoint_seed):
    x = x.detach().requires_grad_(True)
    occ = condition[:, 0:1].clamp(0.0, 1.0)
    s_hm = condition[:, 1:2].clamp(0.0, 1.0)
    g_hm = condition[:, 2:3].clamp(0.0, 1.0)
    prob = torch.sigmoid(x / max(CONNECT_GUIDE_TEMP, 1e-4))
    loss = soft_connectivity_loss(prob, occ, s_hm, g_hm, n_steps=CONNECT_GUIDE_STEPS)
    grad = torch.autograd.grad(loss, x, only_inputs=True)[0]
    scale = ((t.float() + 1.0) / float(N_STEPS)).view(-1, 1, 1, 1)
    guided = (x - CONNECT_GUIDE_SCALE * scale * grad).detach() * free_mask
    return torch.max(guided, endpoint_seed * ENDPOINT_SEED_VALUE)


def sample_path_mask(model, condition):
    condition = condition.to(DEVICE)
    x = torch.randn(1, 1, IMG_SIZE, IMG_SIZE, device=DEVICE)
    free_mask = (1.0 - condition[:, 0:1]).clamp(0.0, 1.0)
    endpoint_seed = endpoint_seed_mask_from_condition(condition, radius=ENDPOINT_SEED_RADIUS)
    model.eval()
    for i in range(N_STEPS - 1, -1, -1):
        t = torch.full((1,), i, dtype=torch.long, device=DEVICE)
        with torch.no_grad():
            x = denoise_step(model, x, t, condition)
            x = torch.max(x * free_mask, endpoint_seed * ENDPOINT_SEED_VALUE)
        if i > 0 and CONNECT_GUIDE_SCALE > 0.0:
            with torch.enable_grad():
                x = connectivity_guidance_step(x, t, condition, free_mask, endpoint_seed)
    return x.squeeze(0).squeeze(0).clamp(0.0, 1.0)


# ---------------------------------------------------------------------------
# Post-processing: threshold -> component -> skeleton -> path
# ---------------------------------------------------------------------------
def disk_mask(shape, center_rc, radius):
    h, w = shape
    rr, cc = np.ogrid[:h, :w]
    return ((rr - int(center_rc[0])) ** 2 + (cc - int(center_rc[1])) ** 2) <= radius ** 2


def mask_to_free_space(mask, free_mask):
    if free_mask is None:
        return mask.astype(bool)
    return np.logical_and(mask.astype(bool), free_mask > 0.5)


def keep_start_goal_component(mask_bin, start_rc, goal_rc, endpoint_radius=2):
    labeled, num = label(mask_bin.astype(bool))
    if num == 0:
        return np.zeros_like(mask_bin, dtype=np.float32), False
    s_disk = disk_mask(mask_bin.shape, start_rc, endpoint_radius)
    g_disk = disk_mask(mask_bin.shape, goal_rc, endpoint_radius)
    best, best_size = None, -1
    for k in range(1, num + 1):
        comp = labeled == k
        if np.logical_and(comp, s_disk).any() and np.logical_and(comp, g_disk).any():
            if int(comp.sum()) > best_size:
                best, best_size = comp, int(comp.sum())
    if best is None:
        return np.zeros_like(mask_bin, dtype=np.float32), False
    return best.astype(np.float32), True


def smooth_probability_mask(prob_mask, free_mask=None, sigma=1.0, blend=0.35):
    p = np.clip(prob_mask.astype(np.float32), 0.0, 1.0)
    out = np.clip((1.0 - blend) * p + blend * gaussian_filter(p, sigma=float(sigma)), 0.0, 1.0)
    if free_mask is not None:
        out = out * free_mask.astype(np.float32)
    return out


def postprocess_mask(prob_mask, free_mask, thr, start_rc, goal_rc, morph_schedule=None):
    prob_soft = smooth_probability_mask(prob_mask, free_mask, SOFT_CLOSE_SIGMA, SOFT_CLOSE_WEIGHT)
    mask_bin = (prob_soft > float(thr)).astype(np.float32) * free_mask.astype(np.float32)
    endpoint_seed = np.logical_or(
        disk_mask(mask_bin.shape, start_rc, POSTPROC_ENDPOINT_SEED_RADIUS),
        disk_mask(mask_bin.shape, goal_rc, POSTPROC_ENDPOINT_SEED_RADIUS),
    ).astype(np.float32) * free_mask.astype(np.float32)
    mask_bin = np.maximum(mask_bin, endpoint_seed)
    if morph_schedule is None:
        morph_schedule = [(0, 0), (1, 0), (2, 0), (2, 1), (3, 1)]
    base = mask_bin.astype(bool)
    for n_close, n_dilate in morph_schedule:
        cand = base.copy()
        for _ in range(n_close):
            cand = binary_closing(cand)
        for _ in range(n_dilate):
            cand = binary_dilation(cand)
        cand = np.maximum(cand.astype(np.float32) * free_mask.astype(np.float32), endpoint_seed)
        picked, ok = keep_start_goal_component(cand, start_rc, goal_rc, ENDPOINT_DISK_RADIUS)
        if ok:
            return picked
    return np.zeros_like(mask_bin, dtype=np.float32)


def select_threshold_by_connectivity(prob_mask, free_mask, start_rc, goal_rc, thr_values=THR_CANDIDATES):
    """Highest threshold that still connects start to goal."""
    thr_desc = sorted([float(t) for t in thr_values], reverse=True)
    for schedule in ([(1, 0)], [(1, 0), (2, 0), (2, 1), (3, 1)]):
        for thr in thr_desc:
            cand = postprocess_mask(prob_mask, free_mask, thr, start_rc, goal_rc, morph_schedule=schedule)
            _, ok = keep_start_goal_component(cand, start_rc, goal_rc, ENDPOINT_DISK_RADIUS)
            if ok:
                return thr, cand
    thr = thr_desc[0] if thr_desc else float(THRESHOLD)
    return thr, postprocess_mask(prob_mask, free_mask, thr, start_rc, goal_rc,
                                 morph_schedule=[(1, 0), (2, 0), (2, 1), (3, 1)])


def rasterize_line(a, b):
    p0, p1 = np.asarray(a, dtype=np.float32), np.asarray(b, dtype=np.float32)
    n = max(int(np.ceil(np.max(np.abs(p1 - p0)))) + 1, 2)
    pixels, last = [], None
    for r, c in zip(np.round(np.linspace(p0[0], p1[0], n)).astype(int),
                    np.round(np.linspace(p0[1], p1[1], n)).astype(int)):
        if (int(r), int(c)) != last:
            last = (int(r), int(c))
            pixels.append(last)
    return pixels


def bridge_segment_cost(line, prob_mask=None, free_mask=None, bridge_radius=MST_BRIDGE_RADIUS):
    if len(line) == 0:
        return 0.0, 0.0
    arr = np.asarray(line, dtype=np.int32)
    if free_mask is not None and np.any(free_mask[arr[:, 0], arr[:, 1]] <= 0.5):
        return 1e12, float('inf')
    euclid = float(np.linalg.norm(arr[-1].astype(np.float32) - arr[0].astype(np.float32)))
    cost = max(euclid, 1e-6)
    if prob_mask is not None:
        probs = np.clip(prob_mask[arr[:, 0], arr[:, 1]].astype(np.float32), 0.0, 1.0)
        cost *= 1.0 + BRIDGE_PROB_PENALTY * float(np.mean(1.0 - probs))
    if bridge_radius:
        cost *= 1.0 + BRIDGE_LENGTH_PENALTY * (max(euclid - bridge_radius, 0.0) / bridge_radius)
    return cost, euclid


def component_bridge_candidates(skel, prob_mask=None, free_mask=None):
    labeled, n_comp = label(skel.astype(np.uint8), structure=np.ones((3, 3), dtype=np.uint8))
    if n_comp <= 1:
        return []
    comps = [np.argwhere(labeled == k).astype(np.int32) for k in range(1, n_comp + 1)]
    n = len(comps)
    cost = np.full((n, n), 1e12, dtype=np.float32)
    info = {}
    for i in range(n):
        for j in range(i + 1, n):
            d2 = ((comps[i][:, None, :].astype(np.float32) - comps[j][None, :, :].astype(np.float32)) ** 2).sum(axis=2)
            ii, jj = np.unravel_index(int(np.argmin(d2)), d2.shape)
            pi, pj = tuple(comps[i][ii].tolist()), tuple(comps[j][jj].tolist())
            line = rasterize_line(pi, pj)
            c, eu = bridge_segment_cost(line, prob_mask, free_mask)
            if c >= 1e11:
                continue
            cost[i, j] = cost[j, i] = c
            info[(i, j)] = (pi, pj, line, c, eu)
            info[(j, i)] = (pj, pi, list(reversed(line)), c, eu)
    if not info:
        return []
    mst = minimum_spanning_tree(cost).toarray()
    return [info[(int(i), int(j))] for i, j in zip(*np.nonzero(mst > 0.0)) if (int(i), int(j)) in info]


def _add_edge(graph, edge_paths, u, v, w, path_uv):
    graph[u].append((v, float(w)))
    graph[v].append((u, float(w)))
    edge_paths[(u, v)] = list(path_uv)
    edge_paths[(v, u)] = list(reversed(path_uv))


def shortest_path_on_skeleton(skel, start_rc, goal_rc, prob_mask=None, free_mask=None, snap_max=SKELETON_SNAP_MAX):
    coords = np.argwhere(skel)
    if len(coords) == 0:
        return None

    def nearest(p):
        d2 = ((coords.astype(np.float32) - np.asarray(p, dtype=np.float32)[None]) ** 2).sum(axis=1)
        k = int(np.argmin(d2))
        return None if np.sqrt(d2[k]) > snap_max else k

    s_idx, g_idx = nearest(start_rc), nearest(goal_rc)
    if s_idx is None or g_idx is None:
        return None
    if s_idx == g_idx:
        return [tuple(coords[s_idx].tolist())]

    idx_map = {tuple(coords[i].tolist()): i for i in range(len(coords))}
    graph = {i: [] for i in range(len(coords))}
    edge_paths = {}
    for i, (r, c) in enumerate(coords):
        for dr, dc in [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]:
            j = idx_map.get((int(r + dr), int(c + dc)))
            if j is not None and j > i:
                _add_edge(graph, edge_paths, i, j, np.hypot(dr, dc),
                          [tuple(coords[i].tolist()), tuple(coords[j].tolist())])
    for pi, pj, line, c, _ in component_bridge_candidates(skel, prob_mask, free_mask):
        u, v = idx_map.get(tuple(pi)), idx_map.get(tuple(pj))
        if u is not None and v is not None:
            _add_edge(graph, edge_paths, u, v, c, line)

    dist = [1e12] * len(coords)
    prev = [-1] * len(coords)
    dist[s_idx] = 0.0
    heap = [(0.0, s_idx)]
    while heap:
        d, u = heapq.heappop(heap)
        if d > dist[u]:
            continue
        if u == g_idx:
            break
        for v, w in graph[u]:
            if d + w < dist[v]:
                dist[v], prev[v] = d + w, u
                heapq.heappush(heap, (d + w, v))
    if prev[g_idx] == -1:
        return None

    idx_path = [g_idx]
    while idx_path[-1] != s_idx:
        idx_path.append(prev[idx_path[-1]])
    idx_path.reverse()
    pixels = [tuple(coords[idx_path[0]].tolist())]
    for u, v in zip(idx_path[:-1], idx_path[1:]):
        pixels.extend(edge_paths[(u, v)][1:])
    return pixels


def resample_path(path_rc, n_points=PATH_LENGTH):
    path = np.asarray(path_rc, dtype=np.float32)
    if len(path) <= 1:
        return np.repeat(path, n_points, axis=0)
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    if cum[-1] < 1e-8:
        return np.repeat(path[:1], n_points, axis=0)
    s = np.linspace(0.0, cum[-1], n_points)
    return np.stack([np.interp(s, cum, path[:, 0]), np.interp(s, cum, path[:, 1])], axis=1)


def project_path_to_free_space(path_rc, free_mask):
    path = np.asarray(path_rc, dtype=np.float32).copy()
    free = free_mask > 0.5
    if len(path) == 0 or not np.any(free):
        return path
    _, (rr_nn, cc_nn) = distance_transform_edt(~free, return_indices=True)
    h, w = free.shape
    for i in range(len(path)):
        r = int(np.clip(np.round(path[i, 0]), 0, h - 1))
        c = int(np.clip(np.round(path[i, 1]), 0, w - 1))
        path[i] = (float(r), float(c)) if free[r, c] else (float(rr_nn[r, c]), float(cc_nn[r, c]))
    return path


def path_obstacle_fraction(path_rc, free_mask):
    path = np.asarray(path_rc)
    h, w = free_mask.shape
    rr = np.clip(np.round(path[:, 0]).astype(int), 0, h - 1)
    cc = np.clip(np.round(path[:, 1]).astype(int), 0, w - 1)
    return float(np.mean(free_mask[rr, cc] <= 0.5))


def smooth_path_with_forces(path_rc, prob_mask, free_mask, n_steps=12, alpha=0.10, beta=0.05, gamma=0.35):
    path = np.asarray(path_rc, dtype=np.float32).copy()
    if len(path) < 3:
        return path
    p = np.clip(prob_mask.astype(np.float32), 0.0, 1.0) * (free_mask > 0.5).astype(np.float32)
    p = smooth_probability_mask(p, free_mask, sigma=1.0, blend=0.35)
    gy_p, gx_p = np.gradient(gaussian_filter(p, sigma=1.0))
    gy_w, gx_w = np.gradient(gaussian_filter(distance_transform_edt(free_mask > 0.5).astype(np.float32), sigma=1.0))
    h, w = p.shape
    for _ in range(int(n_steps)):
        new = path.copy()
        new[1:-1] += alpha * (path[:-2] - 2.0 * path[1:-1] + path[2:])
        rr = np.clip(np.round(new[1:-1, 0]).astype(int), 0, h - 1)
        cc = np.clip(np.round(new[1:-1, 1]).astype(int), 0, w - 1)
        new[1:-1] += beta * np.stack([gy_p[rr, cc], gx_p[rr, cc]], axis=1)
        new[1:-1] += gamma * np.stack([gy_w[rr, cc], gx_w[rr, cc]], axis=1)
        new[:, 0] = np.clip(new[:, 0], 0.0, h - 1.0)
        new[:, 1] = np.clip(new[:, 1], 0.0, w - 1.0)
        rr_all = np.clip(np.round(new[:, 0]).astype(int), 0, h - 1)
        cc_all = np.clip(np.round(new[:, 1]).astype(int), 0, w - 1)
        bad = free_mask[rr_all, cc_all] < 0.5
        new[bad] = path[bad]
        path = new
    return project_path_to_free_space(path, free_mask)


def skeletonize_path_support(prob_mask, free_mask, start_rc, goal_rc, mask_bin=None,
                             base_thr=DISTFIELD_BASE_THR, close_iter=1, endpoint_radius=ENDPOINT_DISK_RADIUS):
    p = gaussian_filter(np.clip(prob_mask.astype(np.float32), 0.0, 1.0) * (free_mask > 0.5), sigma=0.8)
    support = mask_to_free_space(p > base_thr, free_mask)
    if mask_bin is not None:
        support = mask_to_free_space(np.logical_or(support, mask_bin.astype(bool)), free_mask)
    support = np.logical_or(support, disk_mask(support.shape, start_rc, endpoint_radius))
    support = mask_to_free_space(np.logical_or(support, disk_mask(support.shape, goal_rc, endpoint_radius)), free_mask)
    for _ in range(int(close_iter)):
        support = mask_to_free_space(binary_closing(support), free_mask)
    picked, ok = keep_start_goal_component(support.astype(np.float32), start_rc, goal_rc, endpoint_radius)
    if ok:
        support = picked.astype(bool)
    if support.sum() == 0:
        return np.zeros_like(support, dtype=bool)
    skel = mask_to_free_space(skeletonize(support), free_mask)
    skel = np.logical_or(skel, np.logical_and(support, disk_mask(skel.shape, start_rc, endpoint_radius)))
    skel = np.logical_or(skel, np.logical_and(support, disk_mask(skel.shape, goal_rc, endpoint_radius)))
    return mask_to_free_space(skel, free_mask)


def extract_final_path(mask_bin, start_rc, goal_rc, prob_mask, free_mask, path_length=PATH_LENGTH):
    """Returns (skeleton, raw_path, resampled_final_path)."""
    mask_bin = mask_bin.astype(np.float32) * (free_mask > 0.5).astype(np.float32)
    skel = skeletonize_path_support(prob_mask, free_mask, start_rc, goal_rc, mask_bin=mask_bin,
                                    close_iter=max(SKELETON_PRE_CLOSING, 1))
    raw = shortest_path_on_skeleton(skel, start_rc, goal_rc, prob_mask=prob_mask, free_mask=free_mask)
    if raw is None:
        return skel, None, None
    raw = project_path_to_free_space(np.asarray(raw, dtype=np.float32), free_mask)
    raw = smooth_path_with_forces(raw, prob_mask, free_mask, SNAKE_REFINE_STEPS, SNAKE_ALPHA, SNAKE_BETA, 0.35)
    final = project_path_to_free_space(resample_path(raw, path_length), free_mask)
    if path_obstacle_fraction(final, free_mask) > 0.02:
        return skel, raw, None
    return skel, raw, final


def plan_path_multisample(model, grid, start, goal, n_trials=N_SAMPLE_TRIALS, verbose=True):
    """Sample up to n_trials masks; return the first that yields a valid path."""
    condition = build_condition(grid, start, goal).to(DEVICE)
    free = 1.0 - grid.astype(np.float32)
    out = {}
    for trial in range(1, int(n_trials) + 1):
        prob = sample_path_mask(model, condition).detach().cpu().numpy()
        thr, mask_bin = select_threshold_by_connectivity(prob, free, start, goal)
        skel, raw, final = extract_final_path(mask_bin, start, goal, prob, free)
        out = dict(ok=final is not None, trial=trial, prob_mask=prob, selected_threshold=thr,
                   mask_bin=mask_bin, skel=skel, raw_path=raw, final_path=final)
        if verbose:
            print('  [multisample] trial {}/{} {} (thr={:.2f})'.format(
                trial, n_trials, 'success' if out['ok'] else 'failed', thr))
        if out['ok']:
            break
    return out
