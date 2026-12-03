import numpy as np
import utils

class PController:
    def __init__(self, k_v: float = 0.55, k_w: float = 1.0) -> None:
        self.k_v = k_v
        self.k_w = k_w

    def __call__(self, t: int, cur_state: np.ndarray, cur_ref_state: np.ndarray) -> np.ndarray:
        del t
        # Calculate position error
        pos_err = np.hypot(cur_state[0] - cur_ref_state[0], cur_state[1] - cur_ref_state[1])
        # Limit velocity to avoid overshoot
        v = np.clip(self.k_v * pos_err, utils.v_min, utils.v_max)
        
        # Calculate angle difference
        angle_diff = cur_ref_state[2] - cur_state[2]
        angle_diff = np.arctan2(np.sin(angle_diff), np.cos(angle_diff))
        # Limit angular velocity to avoid overshoot
        w = np.clip(self.k_w * angle_diff, utils.w_min, utils.w_max)
        
        return np.array([v, w], dtype=float)
