import numpy as np
import pybullet as p


def solve_ik(
    robot_id: int,
    end_effector_index: int,
    target_pos: list[float],
    rest_poses: list[float] | None = None,
    target_orn: list[float] | None = None,
) -> np.ndarray:
    kwargs = {
        "bodyUniqueId": robot_id,
        "endEffectorLinkIndex": end_effector_index,
        "targetPosition": target_pos,
    }
    if rest_poses is not None:
        kwargs["restPoses"] = rest_poses
    if target_orn is not None:
        kwargs["targetOrientation"] = target_orn

    q = p.calculateInverseKinematics(**kwargs)
    return np.asarray(q, dtype=float)


class QuinticJointTrajectory:
    """Fifth-order polynomial trajectory with zero boundary velocity and acceleration."""

    def __init__(self, q_start: np.ndarray, q_goal: np.ndarray, duration: float):
        if duration <= 0.0:
            raise ValueError("Trajectory duration must be positive.")
        self.q_start = np.asarray(q_start, dtype=float)
        self.q_goal = np.asarray(q_goal, dtype=float)
        self.duration = float(duration)

    def sample(self, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        T = self.duration
        if t <= 0.0:
            zeros = np.zeros_like(self.q_start)
            return self.q_start.copy(), zeros, zeros
        if t >= T:
            zeros = np.zeros_like(self.q_goal)
            return self.q_goal.copy(), zeros, zeros

        s = t / T
        s2 = s * s
        s3 = s2 * s
        s4 = s3 * s
        s5 = s4 * s

        pos_blend = 10.0 * s3 - 15.0 * s4 + 6.0 * s5
        vel_blend = (30.0 * s2 - 60.0 * s3 + 30.0 * s4) / T
        acc_blend = (60.0 * s - 180.0 * s2 + 120.0 * s3) / (T * T)

        delta = self.q_goal - self.q_start
        q_d = self.q_start + delta * pos_blend
        dq_d = delta * vel_blend
        ddq_d = delta * acc_blend
        return q_d, dq_d, ddq_d