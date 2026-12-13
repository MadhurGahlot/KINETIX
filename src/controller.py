import numpy as np
import pybullet as p


class BaseTorqueController:
    def __init__(
        self,
        robot_id: int,
        joint_indices: list[int],
        max_torque: float | list[float] = 150.0,
    ):
        self.robot_id = robot_id
        self.joint_indices = list(joint_indices)
        self.dof = len(self.joint_indices)
        if np.ndim(max_torque) == 0:
            self.max_torque = np.full(self.dof, float(max_torque), dtype=float)
        else:
            self.max_torque = np.asarray(max_torque, dtype=float)

    def _clip(self, tau: np.ndarray) -> list[float]:
        return np.clip(tau, -self.max_torque, self.max_torque).tolist()

    def _gravity_torque(self, q: np.ndarray) -> np.ndarray:
        zeros = [0.0] * self.dof
        tau_g = p.calculateInverseDynamics(self.robot_id, q.tolist(), zeros, zeros)
        return np.asarray(tau_g[: self.dof], dtype=float)


class GravityCompensationController(BaseTorqueController):
    def reset(self) -> None:
        pass

    def compute_torques(self, q, dq, q_d, dq_d, ddq_d, dt: float) -> list[float]:
        q_arr = np.asarray(q, dtype=float)
        return self._clip(self._gravity_torque(q_arr))


class PIDGravityController(BaseTorqueController):
    def __init__(
        self,
        robot_id: int,
        joint_indices: list[int],
        kp: list[float] | np.ndarray,
        ki: list[float] | np.ndarray,
        kd: list[float] | np.ndarray,
        i_clamp: float = 10.0,
        max_torque: float | list[float] = 150.0,
    ):
        super().__init__(robot_id, joint_indices, max_torque=max_torque)
        self.kp = np.asarray(kp, dtype=float)
        self.ki = np.asarray(ki, dtype=float)
        self.kd = np.asarray(kd, dtype=float)
        self.i_clamp = float(i_clamp)
        self._integral_e = np.zeros(self.dof, dtype=float)

    def reset(self) -> None:
        self._integral_e.fill(0.0)

    def compute_torques(self, q, dq, q_d, dq_d, ddq_d, dt: float) -> list[float]:
        q_arr = np.asarray(q, dtype=float)
        dq_arr = np.asarray(dq, dtype=float)
        q_d_arr = np.asarray(q_d, dtype=float)
        dq_d_arr = np.asarray(dq_d, dtype=float)

        e = q_d_arr - q_arr
        de = dq_d_arr - dq_arr

        self._integral_e = np.clip(
            self._integral_e + e * dt, -self.i_clamp, self.i_clamp
        )
        tau_g = self._gravity_torque(q_arr)
        tau = self.kp * e + self.ki * self._integral_e + self.kd * de + tau_g
        return self._clip(tau)


class ComputedTorqueController(BaseTorqueController):
    """Inverse-dynamics control using PyBullet's calculateInverseDynamics."""

    def __init__(
        self,
        robot_id: int,
        joint_indices: list[int],
        kp: list[float] | np.ndarray,
        kd: list[float] | np.ndarray,
        max_torque: float | list[float] = 150.0,
    ):
        super().__init__(robot_id, joint_indices, max_torque=max_torque)
        self.kp = np.asarray(kp, dtype=float)
        self.kd = np.asarray(kd, dtype=float)

    def reset(self) -> None:
        pass

    def compute_torques(self, q, dq, q_d, dq_d, ddq_d, dt: float) -> list[float]:
        q_arr = np.asarray(q, dtype=float)
        dq_arr = np.asarray(dq, dtype=float)
        q_d_arr = np.asarray(q_d, dtype=float)
        dq_d_arr = np.asarray(dq_d, dtype=float)
        ddq_d_arr = np.asarray(ddq_d, dtype=float)

        e = q_d_arr - q_arr
        de = dq_d_arr - dq_arr
        ddq_ref = ddq_d_arr + self.kp * e + self.kd * de

        tau = p.calculateInverseDynamics(
            self.robot_id,
            q_arr.tolist(),
            dq_arr.tolist(),
            ddq_ref.tolist(),
        )
        return self._clip(np.asarray(tau[: self.dof], dtype=float))