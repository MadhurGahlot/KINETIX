import pybullet as p
import pybullet_data


class ArmSimulationEnv:
    def __init__(
        self,
        urdf_path: str = "kuka_iiwa/model.urdf",
        gui: bool = False,
        time_step: float = 1.0 / 240.0,
    ):
        self.time_step = float(time_step)
        connection_mode = p.GUI if gui else p.DIRECT
        self.client_id = p.connect(connection_mode)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.resetSimulation()
        p.setGravity(0.0, 0.0, -9.81)
        p.setTimeStep(self.time_step)

        p.loadURDF("plane.urdf")
        self.robot_id = p.loadURDF(urdf_path, useFixedBase=True)
        self.controllable_joints = self._get_controllable_joints()
        self.disable_default_motors()

    def _get_controllable_joints(self) -> list[int]:
        joints: list[int] = []
        for idx in range(p.getNumJoints(self.robot_id)):
            joint_info = p.getJointInfo(self.robot_id, idx)
            if joint_info[2] != p.JOINT_FIXED:
                joints.append(idx)
        return joints

    def disable_default_motors(self) -> None:
        for j_idx in self.controllable_joints:
            p.setJointMotorControl2(
                bodyUniqueId=self.robot_id,
                jointIndex=j_idx,
                controlMode=p.VELOCITY_CONTROL,
                force=0.0,
            )

    def get_joint_states(self) -> tuple[list[float], list[float]]:
        positions: list[float] = []
        velocities: list[float] = []
        for j_idx in self.controllable_joints:
            state = p.getJointState(self.robot_id, j_idx)
            positions.append(state[0])
            velocities.append(state[1])
        return positions, velocities

    def apply_torques(self, torques: list[float]) -> None:
        p.setJointMotorControlArray(
            bodyUniqueId=self.robot_id,
            jointIndices=self.controllable_joints,
            controlMode=p.TORQUE_CONTROL,
            forces=torques,
        )

    def step(self) -> None:
        p.stepSimulation()

    def disconnect(self) -> None:
        if p.isConnected(self.client_id):
            p.disconnect(self.client_id)