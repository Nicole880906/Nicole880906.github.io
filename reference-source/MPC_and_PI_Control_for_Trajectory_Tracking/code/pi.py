from tqdm import tqdm
from dataclasses import dataclass, field
from pathlib import Path
from scipy.spatial import cKDTree
from value_function import GridValueFunction, ValueFunction, wrap_angle
import hashlib
import os
import utils
import trajectories
import numpy as np


@dataclass
class PiConfig:
    traj: callable
    obstacles: np.ndarray
    ex_space: np.ndarray
    ey_space: np.ndarray
    eth_space: np.ndarray
    v_space: np.ndarray
    w_space: np.ndarray
    Q: np.ndarray
    q: float
    R: np.ndarray
    gamma: float
    num_evals: int
    collision_margin: float
    V: ValueFunction  # your value function implementation
    output_dir: str
    robot_radius: float = 0.3
    collision_cost: float = 20
    num_neighbors: int = 16
    # used by feature-based value function
    v_ex_space: np.ndarray = field(default_factory=lambda: np.array([0.0]))
    v_ey_space: np.ndarray = field(default_factory=lambda: np.array([0.0]))
    v_etheta_space: np.ndarray = field(default_factory=lambda: np.array([0.0]))
    v_alpha: float = 1.0
    v_beta_t: float = 1.0
    v_beta_e: float = 1.0
    v_lr: float = 1e-3
    v_batch_size: int = 1024


def config_pi(obstacles: np.ndarray, traj=trajectories.circle) -> PiConfig:
    ex = np.linspace(-1.5, 1.5, 30)
    ey = np.linspace(-1.5, 1.5, 30)
    eth = np.linspace(-np.pi, np.pi, 25, endpoint=False)
    v = np.linspace(utils.v_min, utils.v_max, 7)
    w = np.linspace(utils.w_min, utils.w_max, 7)
    V = GridValueFunction(utils.T, ex, ey, eth, init_value=0.0)
    return PiConfig(
        traj=traj,
        obstacles=obstacles,
        ex_space=ex,
        ey_space=ey,
        eth_space=eth,
        v_space=v,
        w_space=w,
        Q=np.diag([80.0, 80.0]),
        q=8.0,
        R=np.diag([0.8, 0.8]),
        gamma=0.8,
        num_evals=20,
        collision_margin=0.05,
        num_neighbors=8,
        V=V,
        # Resolve relative to project root, not cwd
        output_dir=str(Path(__file__).resolve().parent.parent / "output"),
    )


class PI:
    def __init__(self, config: PiConfig):
        self.config = config
        self.dt = utils.time_step
        self.sigma = utils.sigma
        self.T = utils.T

        self.nx = len(config.ex_space)
        self.ny = len(config.ey_space)
        self.nth = len(config.eth_space)
        self.nv = len(config.v_space)
        self.nw = len(config.w_space)
        self.na = self.nv * self.nw
        self.ng = self.nx * self.ny * self.nth
        self.n_states = self.T * self.ng

        self.grid_points = self._build_grid_points()
        self._kdtree = cKDTree(self.grid_points)
        self.refs = np.array([config.traj(t) for t in range(self.T + 1)], dtype=float)
        self.actions = np.array(
            [[v, w] for v in config.v_space for w in config.w_space], dtype=float
        )
        self.control_costs = np.sum(self.actions**2 * np.diag(config.R), axis=1)

        self.stage_costs: np.ndarray | None = None
        self.trans_next: np.ndarray | None = None
        self.trans_prob: np.ndarray | None = None
        self.trans_count: np.ndarray | None = None
        self.policy: np.ndarray | None = None

    def _build_grid_points(self) -> np.ndarray:
        ex, ey, eth = np.meshgrid(
            self.config.ex_space,
            self.config.ey_space,
            self.config.eth_space,
            indexing="ij",
        )
        return np.stack([ex, ey, eth], axis=-1).reshape(-1, 3)

    def state_metric_to_index(self, metric_state: np.ndarray) -> tuple:
        ex, ey, eth = metric_state
        eth = wrap_angle(eth)
        ix = int(np.argmin(np.abs(self.config.ex_space - ex)))
        iy = int(np.argmin(np.abs(self.config.ey_space - ey)))
        itheta = int(np.argmin(np.abs(wrap_angle(self.config.eth_space - eth))))
        return ix, iy, itheta

    def state_index_to_metric(self, state_index: tuple) -> np.ndarray:
        t, ix, iy, itheta = state_index
        return np.array(
            [
                self.config.ex_space[ix],
                self.config.ey_space[iy],
                self.config.eth_space[itheta],
            ]
        )

    def state_to_flat(self, t: int, ix: int, iy: int, itheta: int) -> int:
        gi = (ix * self.ny + iy) * self.nth + itheta
        return t * self.ng + gi

    def flat_to_state(self, s: int) -> tuple[int, int, int, int]:
        t = s // self.ng
        gi = s % self.ng
        itheta = gi % self.nth
        gi //= self.nth
        iy = gi % self.ny
        ix = gi // self.ny
        return t, ix, iy, itheta

    def gi_to_flat(self, t: int, gi: int) -> int:
        return t * self.ng + gi

    def control_metric_to_index(self, control_metric: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        v = np.digitize(control_metric[0], self.config.v_space, right=True)
        w = np.digitize(control_metric[1], self.config.w_space, right=True)
        v = np.clip(v, 0, self.nv - 1)
        w = np.clip(w, 0, self.nw - 1)
        return v, w

    def control_index_to_metric(self, v: np.ndarray, w: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        return self.config.v_space[v], self.config.w_space[w]

    def action_to_flat(self, iv: int, iw: int) -> int:
        return iv * self.nw + iw

    def flat_to_action(self, a: int) -> tuple[int, int]:
        return a // self.nw, a % self.nw

    def _collision_mask(self, t: int, ex: np.ndarray, ey: np.ndarray) -> np.ndarray:
        ref = self.refs[t % self.T]
        px = ex + ref[0]
        py = ey + ref[1]
        mask = (px < -3) | (px > 3) | (py < -3) | (py > 3)
        for ox, oy, r_obs in self.config.obstacles:
            min_dist = r_obs + self.config.robot_radius + self.config.collision_margin
            mask |= (px - ox) ** 2 + (py - oy) ** 2 < min_dist**2
        return mask

    def _error_dynamics_batch(self, t: int, e: np.ndarray, u: np.ndarray) -> np.ndarray:
        """e: (N, 3), u: (A, 2) -> (N, A, 3)"""
        ref_k = self.refs[t % self.T]
        ref_kp1 = self.refs[(t + 1) % self.T]

        x = e[:, 0:1] + ref_k[0]
        y = e[:, 1:2] + ref_k[1]
        theta = e[:, 2:3] + ref_k[2]

        v = u[:, 0][None, :]
        w = u[:, 1][None, :]
        half = w * self.dt / 2.0
        sinc = np.ones_like(half)
        large = np.abs(half) >= 1e-6
        sinc[large] = np.sin(half[large]) / half[large]
        sinc[~large] = 1.0 - half[~large] ** 2 / 6.0
        step = self.dt * sinc
        theta_mid = theta + half

        x_next = x + step * np.cos(theta_mid) * v
        y_next = y + step * np.sin(theta_mid) * v
        theta_next = theta + self.dt * w

        ex_next = x_next - ref_kp1[0]
        ey_next = y_next - ref_kp1[1]
        eth_next = np.arctan2(
            np.sin(theta_next - ref_kp1[2]),
            np.cos(theta_next - ref_kp1[2]),
        )
        return np.stack([ex_next, ey_next, eth_next], axis=-1)

    def compute_stage_costs(self):
        costs = np.zeros((self.n_states, self.na), dtype=float)
        q_diag = np.diag(self.config.Q)

        for t in tqdm(range(self.T), desc="Stage costs"):
            e = self.grid_points
            track = e[:, 0] ** 2 * q_diag[0] + e[:, 1] ** 2 * q_diag[1]
            track += self.config.q * (1.0 - np.cos(e[:, 2])) ** 2
            collision_now = self._collision_mask(t, e[:, 0], e[:, 1])

            e_next = self._error_dynamics_batch(t, e, self.actions)
            collision_next = self._collision_mask(
                (t + 1) % self.T, e_next[..., 0], e_next[..., 1]
            )
            collision = collision_now[:, None] | collision_next

            step_cost = track[:, None] + self.control_costs[None, :]
            step_cost = np.where(
                collision,
                step_cost + self.config.collision_cost,
                step_cost,
            )
            costs[t * self.ng : (t + 1) * self.ng] = step_cost

        self.stage_costs = costs

    def compute_transition_matrix(self):
        kmax = self.config.num_neighbors
        trans_next = np.zeros((self.n_states, self.na, kmax), dtype=int)
        trans_prob = np.zeros((self.n_states, self.na, kmax), dtype=float)
        trans_count = np.zeros((self.n_states, self.na), dtype=int)
        inv_var = 1.0 / (self.sigma**2 + 1e-12)
        search_k = min(self.config.num_neighbors * 4, self.ng)
        gi_idx = np.arange(self.ng)

        for t in tqdm(range(self.T), desc="Transitions"):
            t_next = (t + 1) % self.T
            base = t * self.ng
            next_base = t_next * self.ng
            s_idx = base + gi_idx

            for a in range(self.na):
                mean_next = self._error_dynamics_batch(
                    t, self.grid_points, self.actions[a : a + 1]
                )[:, 0, :]

                _, neighbor_idx = self._kdtree.query(mean_next, k=search_k)
                if search_k == 1:
                    neighbor_idx = neighbor_idx[:, None]

                cand_pts = self.grid_points[neighbor_idx]
                diff_v = mean_next[:, None, :] - cand_pts
                diff_v[..., 2] = np.arctan2(np.sin(diff_v[..., 2]), np.cos(diff_v[..., 2]))
                weights = np.exp(-0.5 * np.sum((diff_v**2) * inv_var, axis=2))

                valid = ~self._collision_mask(t_next, cand_pts[..., 0], cand_pts[..., 1])
                weights = np.where(valid, weights, 0.0)

                order = np.argsort(-weights, axis=1)
                top_idx = np.take_along_axis(neighbor_idx, order[:, :kmax], axis=1)
                top_w = np.take_along_axis(weights, order[:, :kmax], axis=1)

                row_sum = top_w.sum(axis=1, keepdims=True)
                fallback = (row_sum[:, 0] == 0)
                top_w = np.divide(top_w, row_sum, where=row_sum > 0, out=top_w)

                trans_next[s_idx, a, :kmax] = next_base + top_idx
                trans_prob[s_idx, a, :kmax] = top_w
                trans_count[s_idx, a] = np.count_nonzero(top_w > 1e-12, axis=1).clip(min=1)

                if np.any(fallback):
                    fb = np.where(fallback)[0]
                    trans_next[base + fb, a, :] = 0
                    trans_prob[base + fb, a, :] = 0
                    trans_next[base + fb, a, 0] = next_base + fb
                    trans_prob[base + fb, a, 0] = 1.0
                    trans_count[base + fb, a] = 1

        self.trans_next = trans_next
        self.trans_prob = trans_prob
        self.trans_count = trans_count

    def init_value_function(self):
        assert isinstance(self.config.V, GridValueFunction)
        self.config.V.values.fill(0.0)
        a0 = self.action_to_flat(self.nv // 2, self.nw // 2)
        self.policy = np.full(self.n_states, a0, dtype=int)

    def _expected_future_values(self, V_flat: np.ndarray) -> np.ndarray:
        """Return expected V[s, a] for all states and actions."""
        kmax = self.config.num_neighbors
        ev = np.zeros((self.n_states, self.na), dtype=float)
        for k in range(kmax):
            ev += self.trans_prob[:, :, k] * V_flat[self.trans_next[:, :, k]]
        return ev

    @utils.timer
    def policy_evaluation(self):
        V = self.config.V.values.reshape(-1)
        idx = np.arange(self.n_states)
        for _ in range(self.config.num_evals):
            ev = self._expected_future_values(V)
            V = self.stage_costs[idx, self.policy] + self.config.gamma * ev[idx, self.policy]
        self.config.V.values[:] = V.reshape(self.config.V.values.shape)

    @utils.timer
    def policy_improvement(self):
        V = self.config.V.values.reshape(-1)
        ev = self._expected_future_values(V)
        q_vals = self.stage_costs + self.config.gamma * ev
        self.policy = np.argmin(q_vals, axis=1).astype(int)

    def _cache_tag(self) -> str:
        """Unique cache id for this trajectory + obstacle setup."""
        traj_name = getattr(self.config.traj, "__name__", "traj")
        obs = np.asarray(self.config.obstacles, dtype=float)
        obs_hash = hashlib.md5(np.ascontiguousarray(np.round(obs, 4)).tobytes()).hexdigest()[:8]
        return f"{traj_name}_{obs_hash}"

    def compute_policy(self, num_iters: int, force_recompute: bool = False) -> None:
        os.makedirs(self.config.output_dir, exist_ok=True)
        tag = self._cache_tag()
        policy_path = os.path.join(self.config.output_dir, f"pi_policy_{tag}.npy")
        value_path = os.path.join(self.config.output_dir, f"pi_value_{tag}.npy")

        if not force_recompute and os.path.exists(policy_path) and os.path.exists(value_path):
            saved_policy = np.load(policy_path)
            if saved_policy.shape[0] == self.n_states:
                print(f"Loading cached policy from {policy_path}")
                self.policy = saved_policy
                self.config.V.values[:] = np.load(value_path)
                return

        print(
            f"PI state space: T={self.T}, grid={self.nx}x{self.ny}x{self.nth}, "
            f"actions={self.na} -> {self.n_states:,} states"
        )
        print(f"Training policy for cache tag: {tag}")
        self.init_value_function()
        print("Precomputing stage costs...")
        self.compute_stage_costs()
        print("Precomputing transition probabilities...")
        self.compute_transition_matrix()
        for i in range(num_iters):
            print(f"PI iteration {i + 1}/{num_iters}")
            self.policy_evaluation()
            self.policy_improvement()
        np.save(policy_path, self.policy)
        np.save(value_path, self.config.V.values)
        print(f"Saved policy to {policy_path}")

    def __call__(self, t: int, cur_state: np.ndarray, cur_ref_state: np.ndarray) -> np.ndarray:
        if self.policy is None:
            raise RuntimeError("Call compute_policy() before using PI online.")

        ex = cur_state[0] - cur_ref_state[0]
        ey = cur_state[1] - cur_ref_state[1]
        eth = wrap_angle(cur_state[2] - cur_ref_state[2])
        ix, iy, itheta = self.state_metric_to_index(np.array([ex, ey, eth]))
        s = self.state_to_flat(t % self.T, ix, iy, itheta)
        iv, iw = self.flat_to_action(self.policy[s])
        return np.array([self.config.v_space[iv], self.config.w_space[iw]])
