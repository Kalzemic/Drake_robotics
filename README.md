# Drake Robotics

A collection of Jupyter notebooks working through core topics in robotics and underactuated control, mostly built on [Drake](https://drake.mit.edu/). The notebooks go from basic kinematics and dynamics, through classical controllers (energy shaping, LQR), to Lyapunov analysis with sums-of-squares, dynamic programming, and trajectory optimization with MPC.

The two main systems used throughout are the **simple pendulum** and the **Acrobot**.

## Notebooks

Suggested reading order:

| Notebook | What it covers |
|---|---|
| [`intro_robotics.ipynb`](intro_robotics.ipynb) | Robotics fundamentals from scratch in NumPy: rotation matrices and homogeneous transforms, forward kinematics, the geometric Jacobian, iterative and differential inverse kinematics, the mass matrix, Coriolis terms (via Christoffel symbols), the gravity vector, and a computed-torque PD controller on a 7-DOF arm. |
| [`pendulum.ipynb`](pendulum.ipynb) | A first Drake model: a custom pendulum `LeafSystem`, wired into a `Diagram`, simulated with `Simulator`, and logged with `LogVectorOutput`. Also renders the system diagram with Graphviz. |
| [`energy_controller.ipynb`](energy_controller.ipynb) | An energy-shaping swing-up controller for Drake's `PendulumPlant`, with an LQR designed around the upright position. |
| [`LQR.ipynb`](LQR.ipynb) | Phase portraits of the nonlinear and linearized pendulum, LQR design with Drake's `LinearQuadraticRegulator`, the closed-loop vector field, and a plot of the value function `V(x) = xᵀSx`. Starts setting up the Acrobot. |
| [`lyapunov.ipynb`](lyapunov.ipynb) | Lyapunov analysis with sums-of-squares (SOS) in `MathematicalProgram`. It finds a polynomial Lyapunov function for the damped pendulum in `(sin θ, cos θ, θ̇)` coordinates, and estimates a region of attraction (ROA) by bisecting on the level set ρ with the S-procedure. |
| [`dynamic_programming.ipynb`](dynamic_programming.ipynb) | Acrobot swing-up with `FittedValueIteration` over a discretized state grid, using a cost that combines energy and balance terms. Includes a closed-loop simulation animated in Meshcat and checks of the energy, actuator power, and how much of the trajectory leaves the grid. |
| [`trajectory_optimization.ipynb`](trajectory_optimization.ipynb) | Direct transcription for a double integrator, then a full pendulum swing-up pipeline: (1) LQR plus an SOS-certified ROA around upright, (2) an offline swing-up trajectory seeded with an energy-based initial guess, (3) online MPC tracking of that trajectory, and (4) a `Supervisor` system that hands control from MPC to LQR once the state enters the certified ROA (`V(e) < ρ`). Visualized in Meshcat. |

## Getting started

### Requirements

- Python 3.10+
- [Drake](https://drake.mit.edu/installation.html) (`pydrake`)
- NumPy, SciPy, Matplotlib
- Jupyter

### Install

```bash
git clone https://github.com/Kalzemic/Drake_robotics.git
cd Drake_robotics

python -m venv .venv
source .venv/bin/activate

pip install drake numpy scipy matplotlib jupyter
```

Drake's pip wheels support Linux and macOS. On Windows, use WSL.

### Run

```bash
jupyter notebook
```

Several notebooks call `StartMeshcat()`. When they do, open the URL it prints, usually `http://localhost:7000`, to watch the 3D animations. The SOS and ROA notebooks need an SDP solver. Drake's pip build ships with open-source solvers (SCS/Clarabel) that can handle these problems. If Mosek is installed and licensed, Drake will use it automatically.

## Topics at a glance

- Rigid-body kinematics and dynamics (forward/inverse kinematics, Jacobians, M, C, G)
- Drake systems framework (`LeafSystem`, `DiagramBuilder`, `Simulator`, loggers, Meshcat)
- Energy-shaping control
- Linear Quadratic Regulator (LQR)
- Lyapunov functions and SOS programming
- Region-of-attraction estimation
- Dynamic programming / fitted value iteration
- Direct transcription trajectory optimization
- Model Predictive Control with LQR handoff

## References

- Russ Tedrake, [*Underactuated Robotics*](https://underactuated.csail.mit.edu/) (MIT 6.8210)
- [Drake documentation](https://drake.mit.edu/)
