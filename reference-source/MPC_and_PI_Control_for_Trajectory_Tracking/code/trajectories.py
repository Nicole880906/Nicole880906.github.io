import numpy as np
import utils


def _periodic_heading(k, xref_fn, yref_fn):
    """Return [x, y, theta] for a periodic parametric curve at time step k."""
    k = k % utils.T
    t = k * utils.time_step
    omega = 2 * np.pi / (utils.T * utils.time_step)
    s = omega * t
    xref = xref_fn(s)
    yref = yref_fn(s)
    vx = (xref_fn(s + 1e-6) - xref) / 1e-6
    vy = (yref_fn(s + 1e-6) - yref) / 1e-6
    thetaref = np.arctan2(vy, vx)
    return [xref, yref, thetaref]


def circle(k, radius=2.0):
    """Counter-clockwise circle centered at the origin."""
    return _periodic_heading(
        k,
        lambda s: radius * np.cos(s),
        lambda s: radius * np.sin(s),
    )


def ellipse(k, a=2.0, b=1.2):
    """Counter-clockwise ellipse centered at the origin."""
    return _periodic_heading(
        k,
        lambda s: a * np.cos(s),
        lambda s: b * np.sin(s),
    )


def rounded_rectangle(k, a=2.2, b=1.5, p=4.0):
    """Rounded rectangle (superellipse-like) closed path."""
    return _periodic_heading(
        k,
        lambda s: a * np.sign(np.cos(s)) * np.abs(np.cos(s)) ** (2.0 / p),
        lambda s: b * np.sign(np.sin(s)) * np.abs(np.sin(s)) ** (2.0 / p),
    )


def lissajous(k, ax=2.0, by=1.6, fx=3, fy=2, phase=np.pi / 3):
    """Lissajous curve with different x/y frequencies."""
    return _periodic_heading(
        k,
        lambda s: ax * np.sin(fx * s + phase),
        lambda s: by * np.sin(fy * s),
    )


TRAJECTORIES = {
    "circle": circle,
    "ellipse": ellipse,
    "rounded_rectangle": rounded_rectangle,
    "lissajous": lissajous,
}


def get_initial_state(traj, k=2):
    """Initial pose on the chosen reference trajectory."""
    return np.array(traj(k), dtype=float)


def obstacles_on_trajectory(
    traj,
    sample_steps=None,
    radius=0.35,
    lateral_offsets=(0.25, -0.2),
):
    """
    Place obstacles near the trajectory with optional normal-direction offsets.

    Args:
        traj: trajectory callable k -> [x, y, theta]
        sample_steps: time indices to sample; defaults to well-separated points
        radius: obstacle radius
        lateral_offsets: signed distances along path-normal direction to avoid
            having every obstacle centered exactly on the trajectory
    """
    if sample_steps is None:
        # Spread obstacles around the loop instead of clustering.
        sample_steps = (utils.T // 8, 5 * utils.T // 8)

    obstacles = []
    for i, k in enumerate(sample_steps):
        x, y, theta = traj(k)
        offset = lateral_offsets[i % len(lateral_offsets)] if len(lateral_offsets) > 0 else 0.0
        # Unit normal to heading direction: [-sin(theta), cos(theta)]
        nx = -np.sin(theta)
        ny = np.cos(theta)
        obstacles.append([x + offset * nx, y + offset * ny, radius])
    return np.array(obstacles, dtype=float)
