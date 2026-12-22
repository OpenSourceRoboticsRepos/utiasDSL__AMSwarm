# CLAUDE.md

Guidance for Claude Code (claude.ai/code) in this repository.

## What it is

AMSwarm (ICRA 2023): online distributed trajectory planning for quadrotor swarms. Collision and
kinematic constraints are written in polar form and solved by alternating minimization, one
equality-constrained QP per iteration. The same ROS package holds the baselines of the paper:
SCP with continuous or on-demand collision avoidance (eigen-quadprog) and ACADO with barrier
function constraints (exported code plus the bundled qpOASES).

## Build

`amswarm/` is a catkin package (ROS 1 Melodic or Noetic, C++17). It needs eigen-quadprog and
`/usr/include/Eigen` -> `/usr/include/eigen3/Eigen`.

GCC >= 8 (Noetic) crashes the SCP and ACADO programs: `computeXYZ()` in
`src/algorithm/optim_scp_swarm.cpp` and `deployAgent()` in `src/main_acado_nav.cpp` are declared
`int` and have no `return`. GCC 7 (Melodic) runs them unmodified, so the image uses Melodic.

## Run

No ROS master is needed. The programs read `params/*.yaml` and write to `data/`, both located with
`ros::package::getPath("amswarm")`.

| Method | Program | Parameter |
| --- | --- | --- |
| Ours (Quadratic / Axiswise) | `swarm_am_nav` | `config_am_swarm.yaml`: `axis_wise` |
| SCP (Continuous / On-demand) | `swarm_scp_nav` | `config_scp_swarm.yaml`: `on_demand` |
| ACADO | `swarm_acado_nav_{2,4,6,8}` | `config_acado_swarm.yaml` (always prints SUCCESS) |

`config_sim_swarm.yaml` with `read_config: true` runs a batch over
`data/point_to_point/config_data/varying_agents/obs_16/drone_<n>_config_<i>.txt`, which is not in
the repository.

## Architecture

- `src/simulator/sim_{am,scp}_swarm.cpp`: receding-horizon loop, one thread per agent and step,
  collision and bound checks, metrics.
- `src/algorithm/run_trajectory_optimizer.cpp`: set-up and one planning step of one agent;
  `solve_position_var.cpp`: the QP iterations; `solve_polar_var.cpp`: closed-form polar variables;
  `obstacles_utils.cpp`: choice of the neighbours and obstacles in conflict.
- `src/algorithm/optim_scp_swarm.cpp`: both SCP baselines.
- `src/main_acado_nav.cpp` with `submodules/codegen_{2,4,6,8}`; `main_acado_gen.cpp` is the generator.

## Docker

- `Dockerfile`: Melodic, eigen-quadprog v1.1.2, the package, non-root user.
- `docker/demo.py` (default command): released files against the authors' stored outputs, and Fig. 4.
- `docker/benchmark.py`: random configurations of Figs. 2 and 3, one method and swarm size per call.
- `docker/sensitivity.py`: spread of the results under 10 micrometre shifts of the starts.
- `docker/swarm_runs.py`: temporary package directory, output parsers, the paper's parameters.
- `docker/reference/`: parameter files and outputs taken from the repository's own history.
