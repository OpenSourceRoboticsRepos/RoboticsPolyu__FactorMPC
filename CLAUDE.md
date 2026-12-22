# CLAUDE.md

Guidance for Claude Code when working in this repository.

## What it is

FactorMPC ("Integrated Planning and Control on Manifolds: Factor Graph Representation and Toolkit", ICRA 2026):
model predictive control of a quadrotor written as a GTSAM factor graph, with control barrier function (CBF)
factors for obstacle avoidance. The ROS 1 package `jpcm` flies a real quadrotor (mavros, motion capture).
**Never start its nodes against a real vehicle from an automated session.**

## Architecture

- `GTSAMIntegration/` the factors. `CBF_factor.*`: distance CBF (`CBFPdFactor`, `CBFPdFactorCylinder`) and
  velocity-extended CBF (`VeCBFPdFactor1`, `VeCBFPdFactorCylinder1`). `factors.*`: thrust/body-rate dynamics,
  IMU, control limits, control smoothness. `JPCM.*`, `Marginalization.*`: joint positioning and control.
- `src/`, `app/`, `include/`, `launch/`, `config/` the ROS node (state machine, controller, parameters).
- `test/test_jpcm.cpp` calls the controller with a hovering state; needs ROS and `quadrotor_msgs`, `uav_utils`
  (from Fast-Drone-250, not in this repository).
- Convention: the CBF residual is `h + alpha * dh/dt >= 0` (alpha multiplies the derivative), while the
  paper writes `dh/dt + alpha * h >= 0`. `beta` in the code is gamma in the paper.

## Simulation

The simulator is in another repository, RoboticsPolyu/IPN_MPC. The commit of the paper's time
(b6a21ae, 16 September 2025, `app/JPCM_TGyro_CBF_Test.cpp`) uses GTSAM 4.0.3; its present master is a
rewrite for GTSAM 4.3.

## Docker

```bash
docker build -t factormpc:demo .
docker run --rm factormpc:demo                      # Fig. 5 and Fig. 6, factors of this repository
docker run --rm factormpc:demo python3 /opt/FactorMPC/docker/sim/run_demo.py --factors ipn
```

- `Dockerfile` Ubuntu 20.04, GTSAM 4.0.3, IPN_MPC at b6a21ae without its window.
- `docker/sim/overlay/` headers that connect the simulator to `GTSAMIntegration/` and replace the Pangolin window.
- `docker/sim/run_demo.py` runs the five simulations, compares with the paper, prints `[demo] RESULT`.
- `docker/sim/check_jacobians.cpp` analytic against numerical derivatives.
- Environment: `OUT_DIR` (logs and figure), `REF_Y_OFFSET`, `MEAS_SEED` (simulator overrides).
