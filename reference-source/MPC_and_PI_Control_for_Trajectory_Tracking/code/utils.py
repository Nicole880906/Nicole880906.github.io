from pathlib import Path

import matplotlib.image as mpimg
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import animation
from matplotlib.transforms import Affine2D
from time import time
from tqdm import tqdm

# Project root is one level above code/
_PROJECT_ROOT = Path(__file__).resolve().parent.parent
_CAR_SPRITE_PATH = _PROJECT_ROOT / "assets" / "car.png"
_GIF_DIR = _PROJECT_ROOT / "gif"

v_max = 1
v_min = 0.1
w_max = 1
w_min = -1
time_step = 0.5  # time between steps in seconds
T = 100
sim_time = 150  # simulation time
sigma = np.array([0.04, 0.04, 0.004])


def sinc(x):
    if np.abs(x) < 1e-6:
        return 1 - x**2 / 6
    return np.sin(x) / x


# Unicycle dynamics (matches PI / MPC planning model)
def car_next_state(time_step, cur_state, control, noise=True):
    x, y, theta = cur_state
    v, w = control[0], control[1]
    x_next = x + time_step * sinc(w * time_step / 2) * np.cos(theta + w * time_step / 2) * v
    y_next = y + time_step * sinc(w * time_step / 2) * np.sin(theta + w * time_step / 2) * v
    theta_next = theta + time_step * w
    next_state = np.array([x_next, y_next, theta_next])
    if noise:
        w_xy = np.random.normal(0, sigma[0], 2)
        w_theta = np.random.normal(0, sigma[2], 1)
        next_state += np.concatenate((w_xy, w_theta))
    return next_state


def _ensure_car_sprite() -> Path:
    if not _CAR_SPRITE_PATH.exists():
        import importlib.util

        script = _PROJECT_ROOT / "assets" / "generate_car_sprite.py"
        spec = importlib.util.spec_from_file_location("generate_car_sprite", script)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        module.generate_car_sprite(_CAR_SPRITE_PATH)
    return _CAR_SPRITE_PATH


def _load_car_image() -> np.ndarray:
    return mpimg.imread(_ensure_car_sprite())


def _car_extent(size: float) -> tuple[float, float, float, float]:
    """Extent in world units; sprite faces +x."""
    return (-0.35 * size, 0.65 * size, -0.25 * size, 0.25 * size)


def _add_car_sprite(ax, img, x, y, theta, size=1.0, alpha=1.0, zorder=5):
    artist = ax.imshow(
        img,
        extent=_car_extent(size),
        origin="upper",
        alpha=alpha,
        zorder=zorder,
        transform=Affine2D().rotate(theta).translate(x, y) + ax.transData,
    )
    return artist


def _update_car_sprite(artist, ax, x, y, theta):
    artist.set_transform(Affine2D().rotate(theta).translate(x, y) + ax.transData)


def plot_trajectory(
    car_states,
    ref_traj,
    obstacles,
    t,
    time_step,
    save=False,
    method_name=None,
    trajectory_name=None,
    avg_iter_time_ms=None,
    error_trans=None,
    error_rot=None,
):
    init_state = car_states[0, :]
    car_img = _load_car_image()
    car_size = 0.65

    def init():
        return (path, current_state, target_state)

    def animate(i):
        x = car_states[i, 0]
        y = car_states[i, 1]
        th = car_states[i, 2]

        if i == 0:
            path.set_data(np.array([]), np.array([]))
        path.set_data(np.hstack((path.get_xdata(), x)), np.hstack((path.get_ydata(), y)))

        _update_car_sprite(current_state, ax, x, y, th)

        x_ref, y_ref, th_ref = ref_traj[i]
        _update_car_sprite(target_state, ax, x_ref, y_ref, th_ref)

        return (path, current_state, target_state)

    circles = []
    for obs in obstacles:
        circles.append(plt.Circle((obs[0], obs[1]), obs[2], color="gray", alpha=0.5))
    # create figure and axes
    fig, ax = plt.subplots(figsize=(6, 6))
    min_scale_x = min(init_state[0], np.min(ref_traj[:, 0])) - 1.5
    max_scale_x = max(init_state[0], np.max(ref_traj[:, 0])) + 1.5
    min_scale_y = min(init_state[1], np.min(ref_traj[:, 1])) - 1.5
    max_scale_y = max(init_state[1], np.max(ref_traj[:, 1])) + 1.5
    ax.set_xlim(left=min_scale_x, right=max_scale_x)
    ax.set_ylim(bottom=min_scale_y, top=max_scale_y)
    for circle in circles:
        ax.add_patch(circle)
    # create lines:
    #   path
    (path,) = ax.plot([], [], "k", linewidth=2)

    current_state = _add_car_sprite(
        ax, car_img, init_state[0], init_state[1], init_state[2], size=car_size, alpha=1.0, zorder=6
    )
    target_state = _add_car_sprite(
        ax,
        car_img,
        ref_traj[0, 0],
        ref_traj[0, 1],
        ref_traj[0, 2],
        size=car_size,
        alpha=0.45,
        zorder=5,
    )

    #   reference trajectory
    ax.scatter(ref_traj[:, 0], ref_traj[:, 1], marker=".", color="black", s=10)

    if method_name is not None:
        ax.set_title(method_name.upper(), fontsize=12, fontweight="bold")

    if avg_iter_time_ms is not None and error_trans is not None and error_rot is not None:
        ax.text(
            0.02,
            0.98,
            f"Avg iteration time: {avg_iter_time_ms:.2f} ms\n"
            f"Final error_trans: {error_trans:.4f}\n"
            f"Final error_rot: {error_rot:.4f}",
            transform=ax.transAxes,
            va="top",
            ha="left",
            fontsize=9,
            family="monospace",
            bbox=dict(boxstyle="round", facecolor="white", alpha=0.85),
        )

    sim = animation.FuncAnimation(
        fig=fig,
        func=animate,
        init_func=init,
        frames=len(t),
        interval=time_step * 100,
        blit=False,
        repeat=True,
    )
    plt.show()

    if save == True:
        print("Saving animation...")
        _GIF_DIR.mkdir(parents=True, exist_ok=True)
        controller = method_name or "controller"
        traj = trajectory_name or "traj"
        out_path = _GIF_DIR / f"{controller}_{traj}.gif"
        sim.save(str(out_path), writer="pillow", fps=15)
        print(f"Saved {out_path}")

    return


def timer(func):
    def wrap_func(*args, **kwargs):
        t1 = time()
        result = func(*args, **kwargs)
        t2 = time()
        tqdm.write(f"{func.__name__!r} executed in {(t2-t1):.4f}s")
        return result

    return wrap_func

