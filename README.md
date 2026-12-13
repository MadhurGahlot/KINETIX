# 🦾 KINETIX — Articulated Manipulator Dynamics & Torque Control

![Python](https://img.shields.io/badge/Python-3.11-3776AB?logo=python&logoColor=white)
![PyBullet](https://img.shields.io/badge/Simulator-PyBullet-FF6F00)
![NumPy](https://img.shields.io/badge/Math-NumPy-013243?logo=numpy&logoColor=white)
![Platform](https://img.shields.io/badge/Platform-Windows%2010%2F11-0078D6?logo=windows&logoColor=white)

**KINETIX** (*Kinematics & Inverse-dynamics Trajectory Execution*) is a simulation-first **Robotics & Control Theory** project developed using Python and PyBullet on Windows.

The project implements direct joint-torque control (`p.TORQUE_CONTROL`) on a 7-DOF KUKA iiwa robotic manipulator (`kuka_iiwa/model.urdf`). It provides a physics-based environment to design, test, and benchmark classical robotic control algorithms across smooth trajectories and external disturbances without requiring physical laboratory hardware.

---

## 🎯 Project Goal

The goal of KINETIX is to develop a modular and deterministic physics testbed for multi-degree-of-freedom (DOF) robotic manipulator control.

The system allows us to:

- Load articulated URDF robot models in a 240 Hz rigid-body physics environment.
- Apply direct joint torques (N·m) by bypassing built-in position and velocity servos.
- Solve Inverse Kinematics (IK) for 3D task-space target poses.
- Generate smooth quintic polynomial trajectories in joint space.
- Compare Gravity Compensation, Joint PID + Gravity Compensation, and Computed-Torque Control.
- Inject external force disturbances and evaluate recovery performance.
- Record simulation telemetry and generate quantitative performance graphs, including RMSE, overshoot, settling time, and peak torque.

---

## ✅ Features

| Feature | Description |
|---|---|
| ⚙️ **Direct Torque Control** | Disables PyBullet's default velocity motors (`force=0.0`) so controllers drive joints using computed torques. |
| 🦾 **7-DOF Manipulator Model** | Uses the KUKA iiwa URDF model with automatic filtering of fixed joints (`p.JOINT_FIXED`). |
| 🎯 **Inverse Kinematics** | Converts 3D target coordinates into valid joint configurations using `solve_ik`. |
| 📈 **Quintic Trajectory Planner** | Generates smooth fifth-order polynomial trajectories with zero initial and final velocity and acceleration. |
| ⚖️ **Gravity Compensation** | Computes static gravity torques `g(q)` to maintain robotic arm poses against gravitational forces. |
| 🎛️ **PID + Gravity Control** | Combines proportional, integral (with anti-windup clamping), and derivative feedback with gravity compensation. |
| 🧠 **Computed-Torque Control** | Uses inverse dynamics to compensate for nonlinear inertial and Coriolis/centrifugal coupling effects. |
| 💥 **Disturbance Testing** | Supports external force injection using `p.applyExternalForce` to evaluate recovery performance. |
| 📊 **Telemetry & Visualization** | Records joint states, errors, and torques in CSV files and generates Matplotlib evaluation plots. |
| 🧪 **Headless Test Suite** | Runs automated PyBullet `p.DIRECT` verification tests before launching GUI demonstrations. |

---

## 🧠 Control Architecture & Pipeline

The KINETIX architecture follows a modular control pipeline:

```text
       3D Target Waypoint (x, y, z)
                    |
                    ▼
          Inverse Kinematics (IK)
               solve_ik()
                    |
                    ▼
         Quintic Trajectory Planner
                    |
                    ▼
          q_d(t), dq_d(t), ddq_d(t)
                    |
                    ▼
             Torque Controller
        ┌───────────┼────────────┐
        ▼           ▼            ▼
     Gravity      PID +       Computed-
    Compensation Gravity       Torque
        └───────────┼────────────┘
                    |
                    ▼
              Torque Output
                  τ (N·m)
                    |
                    ▼
          PyBullet Physics Engine
                 240 Hz
                    |
                    ▼
            Joint State Feedback
                q(t), dq(t)
                    |
                    ▼
           CSV Telemetry Logging
                    |
                    ▼
           Matplotlib Evaluation
```

### Control Laws Implemented

**1. Gravity Compensation**

Provides the torque required to compensate for gravitational forces.

\[
\tau = g(q)
\]

**2. Joint PID + Gravity Compensation**

Combines PID feedback with gravity compensation to track desired joint positions.

\[
\tau = K_p e + K_i\int e\,dt + K_d\dot e + g(q)
\]

Where:

- \(e = q_d-q\) is the position error.
- \(K_p\) is the proportional gain.
- \(K_i\) is the integral gain.
- \(K_d\) is the derivative gain.
- \(g(q)\) is the gravity compensation torque.

**3. Computed-Torque Control (Inverse Dynamics)**

Uses the robot's dynamic model to compensate for nonlinear effects and improve trajectory tracking.

\[
\tau = M(q)(\ddot q_d+K_p e+K_d\dot e)
+C(q,\dot q)\dot q+g(q)
\]

Where:

- \(M(q)\) is the joint-space inertia matrix.
- \(C(q,\dot q)\dot q\) represents Coriolis and centrifugal effects.
- \(g(q)\) represents gravitational effects.

---

## 🏗️ Tech Stack

| Component | Technology |
|---|---|
| Programming Language | Python 3.11 (64-bit) |
| Physics Engine | PyBullet |
| Robotic Model | KUKA iiwa 7-DOF |
| Numerical Computation | NumPy |
| Visualization | PyBullet OpenGL GUI |
| Data Visualization | Matplotlib |
| Configuration | PyYAML |
| Testing | PyBullet DIRECT Mode |
| Version Control | Git & GitHub |
| Target Platform | Windows 10 / 11 |

---

## 📁 Project Structure

```text
KINETIX/
│
├── .antigravityignore
├── .gitignore
│
├── config/
│   └── gains.yaml
│
├── data/
│   └── logs/
│       ├── telemetry.csv
│       └── plots/
│
├── src/
│   ├── __init__.py
│   ├── sim_env.py
│   ├── kinematics.py
│   ├── controllers.py
│   └── logger.py
│
├── test/
│   └── test_core.py
│
├── main.py
├── requirements.txt
└── README.md
```

### Module Responsibilities

| Module | Responsibility |
|---|---|
| `sim_env.py` | PyBullet world setup, joint discovery, and torque application. |
| `kinematics.py` | Inverse kinematics solver and quintic trajectory generation. |
| `controllers.py` | Gravity compensation, PID + gravity, and computed-torque controllers. |
| `logger.py` | CSV telemetry recording and performance metrics. |
| `gains.yaml` | Controller gains and target waypoint configuration. |
| `test_core.py` | Headless verification of core simulation functionality. |
| `main.py` | Command-line runner for simulation modes and GUI demonstrations. |

---

## ⚙️ Development Setup (Windows)

### Prerequisites

- Windows 10 / 11
- Python 3.11 (64-bit)
- Git
- Visual Studio Code (recommended)

**Important:** Python 3.11 (64-bit) is recommended for compatibility with precompiled PyBullet wheels on Windows, avoiding the need for Visual Studio C++ Build Tools in typical installations.

### 1. Clone the Repository

```powershell
git clone https://github.com/MadhurGahlot/kinetix.git

cd kinetix
```

### 2. Create and Activate the Virtual Environment

```powershell
py -3.11 -m venv kinetix

.\kinetix\Scripts\Activate.ps1
```

### 3. Upgrade pip

```powershell
python -m pip install --upgrade pip
```

### 4. Install Dependencies

```powershell
pip install -r requirements.txt
```

---

## 🧪 Testing & Verification

KINETIX includes a headless test suite using PyBullet's `p.DIRECT` mode.

Run the following command:

```powershell
python test\test_core.py
```

The test suite verifies:

- Simulation environment initialization.
- Movable joint discovery and indexing.
- Trajectory generation and boundary conditions.
- Controller torque output validity.
- Core simulation functionality.

**Expected Output:**

```text
All KINETIX src tests passed.
```

---

## 🚀 Development Roadmap

### Phase 1 — Simulation Baseline

- [x] Configure Windows Python 3.11 virtual environment.
- [x] Build `ArmSimulationEnv` with movable joint filtering.
- [x] Disable default joint motors using `force=0.0`.
- [x] Verify deterministic 240 Hz physics stepping.

### Phase 2 — Kinematics & Core Controllers

- [x] Implement Inverse Kinematics wrapper (`solve_ik`).
- [x] Implement quintic trajectory generation.
- [x] Build `GravityCompensationController`.
- [x] Build `PIDGravityController`.
- [x] Build `ComputedTorqueController`.
- [x] Pass headless verification suite (`test/test_core.py`).

### Phase 3 — Disturbance Injection & Gain Tuning

- [ ] Add timed and keyboard-triggered external force disturbances.
- [ ] Implement external force injection using `p.applyExternalForce`.
- [ ] Tune per-joint PID gains (`Kp`, `Ki`, `Kd`) in `config/gains.yaml`.

### Phase 4 — Telemetry, Graphs & Final Demonstration

- [ ] Complete CSV logging (`src/logger.py`).
- [ ] Complete CLI runner (`main.py`).
- [ ] Generate Matplotlib controller comparison plots.
- [ ] Evaluate RMSE, overshoot, settling time, and peak torque.
- [ ] Prepare the live GUI demonstration.
- [ ] Prepare the final technical report.

---

## 🤝 Team Collaboration Guidelines

To maintain consistency and reproducibility across the project:

1. Use SI units throughout all physics calculations:
   - Distance: meters (m)
   - Angle: radians (rad)
   - Time: seconds (s)
   - Force: Newtons (N)
   - Torque: Newton-meters (N·m)

2. Maintain a fixed physics timestep of:

   \[
   \Delta t = \frac{1}{240}\text{ seconds}
   \]

3. Run the headless test suite before pushing changes:

   ```powershell
   python test\test_core.py
   ```

4. Never commit the virtual environment, Python cache directories, or generated simulation artifacts.

5. Keep controller implementations modular and maintain consistent interfaces across all control algorithms.

---

## 🎓 Project Context

**Project Type:** Robotics Minor Project

**Domain:** Robotics, Dynamics, and Control Systems

**Focus Areas:**
- Robotic Manipulator Kinematics
- Inverse Kinematics
- Robot Dynamics and Inverse Dynamics
- Joint-Level Torque Control
- Classical Control Theory
- Trajectory Planning
- Physics-Based Simulation

KINETIX explores the mathematical and computational foundations of robotic manipulator control through a simulation-first development approach.

---

## 📬 Contact & Links

**Developer:** Madhur Gahlot , Ishann Sugandh

- **GitHub:** [Madhur Gahlot](https://github.com/MadhurGahlot) 
- **GitHub:** [Ishann Sugandh](https://github.com/Sugandh04)
- **Repository:** [KINETIX](https://github.com/MadhurGahlot/kinetix)
- **Email:** 236301126@gkv.ac.in
- **Email:** 236301101@gkv.ac.in

---

<p align="center">
  <b>Built with Python, PyBullet, NumPy & Robotics Control Theory 🦾</b>
</p>