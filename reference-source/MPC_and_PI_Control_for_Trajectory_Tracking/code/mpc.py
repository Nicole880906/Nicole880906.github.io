import casadi
import numpy as np
import utils
import trajectories

def wrap_angle(x):
    return casadi.atan2(casadi.sin(x), casadi.cos(x))


class MPC:
    def __init__(self, obstacles: np.ndarray, traj=trajectories.circle, horizon: int = 20, gamma: float = 0.8, 
                Q: np.ndarray = np.diag([200.0, 200.0]), q: float = 10.0, 
                R: np.ndarray = np.diag([0.8, 0.8]), collision_margin: float = 0.0) -> None:

        # fixed parameters
        self.traj = traj
        self.dt = utils.time_step
        self.robot_radius = 0.3
        
        # variable parameters
        self.obstacles = obstacles
        self.horizon = horizon
        self.gamma = gamma
        self.collision_margin = collision_margin
        self.Q = Q
        self.q = q
        self.R = R

        self.pre_control = np.tile([0.5, 0.0], self.horizon)
        self.solver, self.lbx, self.ubx, self.lbg, self.ubg = self.build_solver()

    def state_err(self, e, Q):
        pos_err = casadi.vertcat(e[0], e[1])
        rot_err = 1 - casadi.cos(e[2])
        return pos_err.T @ Q @ pos_err + self.q * rot_err ** 2

    def stage_cost(self, e, u, Q, R):
        state_cost = self.state_err(e, Q)
        control_cost = u.T @ R @ u
        return state_cost + control_cost

    def sinc(self, x):
        return casadi.if_else(
            casadi.fabs(x) < 1e-6,
            1 - x**2 / 6,
            casadi.sin(x) / x
    )

    def next_err(self, e, ref_cur, ref_next, u):
        
        # current robot state
        x = ref_cur[0] + e[0]
        y = ref_cur[1] + e[1]
        theta = ref_cur[2] + e[2]

        # control input
        v, w = u[0], u[1]

        # next robot state
        x_next = x + self.dt * self.sinc(w * self.dt / 2) * casadi.cos(theta + w * self.dt / 2) * v
        y_next = y + self.dt * self.sinc(w * self.dt / 2) * casadi.sin(theta + w * self.dt / 2) * v
        theta_next = theta + self.dt * w

        # next error
        x_next_err = x_next - ref_next[0]
        y_next_err = y_next - ref_next[1]
        theta_next_err = wrap_angle(theta_next - ref_next[2])

        return casadi.vertcat(x_next_err, y_next_err, theta_next_err)

    def obstacle_constraints(self, e, ref_cur):
        
        # current robot state
        x = ref_cur[0] + e[0]
        y = ref_cur[1] + e[1]
        constraints = []

        # boundary constraints
        constraints.append(x + 3)
        constraints.append(3 - x)
        constraints.append(y + 3)
        constraints.append(3 - y)

        # obstacle constraints
        for obs in self.obstacles:
            obs_x = float(obs[0])
            obs_y = float(obs[1])
            obs_radius = float(obs[2])

            min_dist = (obs_radius + self.robot_radius + self.collision_margin) ** 2
            constraint = (x - obs_x) ** 2 + (y - obs_y) ** 2 - min_dist
            constraints.append(constraint)
        return constraints

    def build_solver(self):
        
        T = self.horizon
        Q = casadi.DM(self.Q)
        R = casadi.DM(self.R)
        U = casadi.MX.sym("U", 2, T)
        e0 = casadi.MX.sym("e0", 3)
        ref = casadi.MX.sym("ref", 3 * (T + 1))

        cost = 0
        constraints = []
        e = e0

        for t in range(T):
            ref_cur = ref[3 * t : 3 * t + 3]
            ref_next = ref[3 * (t + 1) : 3 * (t + 2)]
            u_k = U[:, t]

            cost += self.gamma**t * self.stage_cost(e, u_k, Q, R)
            constraints.extend(self.obstacle_constraints(e, ref_cur))
            e = self.next_err(e, ref_cur, ref_next, u_k)

        cost += (self.gamma**T) * self.state_err(e, Q)
        constraints.extend(self.obstacle_constraints(e, ref[3 * T : 3 * T + 3]))

        # nonlinear program
        nlp = { "x": casadi.reshape(U, 2 * T, 1), 
                "f": cost, 
                "g": casadi.vertcat(*constraints), 
                "p": casadi.vertcat(e0, ref)}

        solver = casadi.nlpsol( "S",
                                "ipopt",
                                nlp,
                                {"ipopt.print_level": 0, "print_time": 0, "ipopt.max_iter": 300, "ipopt.tol": 1e-4})

        # lower and upper bounds on x (U)
        lbx = np.tile([utils.v_min, utils.w_min], T)
        ubx = np.tile([utils.v_max, utils.w_max], T)
        # lower and upper bounds on g (constraints)
        lbg = np.zeros(len(constraints))
        ubg = np.full(len(constraints), np.inf)
        return solver, lbx, ubx, lbg, ubg

    def __call__(self, t: int, cur_state: np.ndarray, cur_state_ref: np.ndarray) -> np.ndarray:
        
        x_err = cur_state[0] - cur_state_ref[0]
        y_err = cur_state[1] - cur_state_ref[1]
        rot_err = np.arctan2(np.sin(cur_state[2] - cur_state_ref[2]), np.cos(cur_state[2] - cur_state_ref[2]))
        err = np.array([x_err, y_err, rot_err])

        # reference trajectory
        ref = []
        for i in range(self.horizon + 1):
            ref.append(self.traj(t + i))
        ref = np.array(ref, dtype=float).reshape(-1)

        u_prev = self.pre_control.reshape(-1)
        x0 = np.concatenate([u_prev[2:], u_prev[-2:]])
        sol = self.solver( x0 = x0,
                           lbx = self.lbx,
                           ubx = self.ubx,
                           lbg = self.lbg,
                           ubg = self.ubg,
                           p = np.concatenate([err, ref]))

        u_opt = np.array(sol["x"]).reshape(-1)
        u = u_opt[:2]
        self.pre_control = u_opt.reshape(self.horizon, 2)
        return u
