from pathlib import Path
import sys
import numpy as np

ROOT_DIR = Path(__file__).resolve().parent.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from src.controller import (
    ComputedTorqueController,
    GravityCompensationController,
    PIDGravityController,
)
from src.kinemetics import QuinticJointTrajectory, solve_ik
from src.sim_env import ArmSimulationEnv


def test_quintic_boundaries() -> None:
    q_start = np.zeros(7)
    q_goal = np.array([0.4, -0.3, 0.2, -0.5, 0.1, 0.3, -0.2])
    traj = QuinticJointTrajectory(q_start, q_goal, duration=2.0)

    q0, dq0, ddq0 = traj.sample(0.0)
    q1, dq1, ddq1 = traj.sample(2.0)
    assert np.allclose(q0, q_start) and np.allclose(dq0, 0.0) and np.allclose(ddq0, 0.0)
    assert np.allclose(q1, q_goal) and np.allclose(dq1, 0.0) and np.allclose(ddq1, 0.0)


def test_env_and_controllers() -> None:
    env = ArmSimulationEnv(gui=False)
    try:
        dof = len(env.controllable_joints)
        assert dof == 7
        ee_idx = env.controllable_joints[-1]
        q_init, _ = env.get_joint_states()
        q_goal = solve_ik(env.robot_id, ee_idx, [0.45, 0.10, 0.45], rest_poses=q_init)[:dof]
        traj = QuinticJointTrajectory(np.asarray(q_init), q_goal, duration=1.0)

        controllers = [
            GravityCompensationController(env.robot_id, env.controllable_joints),
            PIDGravityController(
                env.robot_id,
                env.controllable_joints,
                kp=np.full(dof, 80.0),
                ki=np.full(dof, 2.0),
                kd=np.full(dof, 12.0),
            ),
            ComputedTorqueController(
                env.robot_id,
                env.controllable_joints,
                kp=np.full(dof, 100.0),
                kd=np.full(dof, 20.0),
            ),
        ]

        for ctrl in controllers:
            ctrl.reset()
            for step in range(120):
                t = step * env.time_step
                q, dq = env.get_joint_states()
                q_d, dq_d, ddq_d = traj.sample(t)
                tau = ctrl.compute_torques(
                    np.asarray(q), np.asarray(dq), q_d, dq_d, ddq_d, env.time_step
                )
                assert len(tau) == dof and np.all(np.isfinite(tau))
                env.apply_torques(tau)
                env.step()
    finally:
        env.disconnect()


if __name__ == "__main__":
    test_quintic_boundaries()
    test_env_and_controllers()
    print("All KINETIX src tests passed.")