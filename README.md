# G1 Humanoid Sim

Simulation and low-level control tooling for the Unitree G1 humanoid robot,
built around the MuJoCo physics engine.

This repository bundles two complementary tools:

1. **MuJoCo + ROS 2 policy deployment** — `scripts/deploy_mujoco_ros2.py`
   runs a trained G1 locomotion policy (from a `legged_gym` / `unitree_rl_gym`
   training run) inside MuJoCo, and bridges it to ROS 2 by subscribing to
   `/cmd_vel` and publishing odometry and a TF transform.
2. **Real-robot low-level wave demo** — `scripts/wave_g1.py` talks directly to
   the G1 over the Unitree SDK 2 low-level protocol, briefly holding all 29
   motors in position and then ramping the left shoulder pitch to make the
   robot wave.

## Contents

```
g1-humanoid-sim/
├── scripts/
│   ├── deploy_mujoco_ros2.py   # MuJoCo policy sim + ROS 2 vel/odom/TF bridge
│   └── wave_g1.py              # Unitree SDK2 low-level shoulder-wave demo
└── README.md
```

## Prerequisites

- Python 3.10+
- [MuJoCo](https://mujoco.org/) (`pip install mujoco`)
- A ROS 2 distribution (>= Humble)
- [unitree_sdk2_python](https://github.com/unitreerobotics/unitree_sdk2_python)
  (for `wave_g1.py` against a real robot)
- The trained policy and config tree from your `legged_gym` training
  environment (for the MuJoCo deployment)

## Usage

### 1. MuJoCo policy deployment with ROS 2

Place the RL policy and its config inside your `legged_gym` deployment
tree, then launch the simulator from a sourced ROS 2 environment with a
config file:

```bash
python scripts/deploy_mujoco_ros2.py <config_file>
```

The config file (YAML, resolved under
`$LEGGED_GYM_ROOT_DIR/deploy/deploy_mujoco/configs/`) specifies the trained
policy path, the MJCF model, PD gains, default joint angles, observation
normalization scales, and the command scaling.

While running:

- Subscribe to `/cmd_vel` (`geometry_msgs/Twist`) to steer the robot —
  linear `x`/`y` and angular `z` velocity are read every control step.
- The node publishes root state to `/odom` (`nav_msgs/Odometry`) and
  broadcasts the `odom -> base_link` TF transform.

Adjust the control constants (PD gains, scales, control decimation) to match
the policy your run was trained with.

### 2. Real-robot shoulder wave (`wave_g1.py`)

With the robot powered up and reachable on the loopback interface, run:

```bash
python scripts/wave_g1.py
```

The script initializes a single-channel low-level publisher on `rt/lowcmd`,
sets a mild position-hold stiffness on all 29 joints for 2 seconds, then
ramps the left shoulder pitch up to 0.6 rad and holds it.

> **Safety:** the `udp`/loopback `LowCmd` channel drives real actuators.
> Confirm the actuator index and gains for your exact robot configuration
> before running on hardware, and keep emergency / E-stop accessible.

## Configuration notes

- `m.opt.timestep` and the control decimation determine the effective
  control rate against the sim stepping rate.
- Observation vectors are assembled to match the training-time ordering:
  angular velocity, gravity orientation, commanded velocity, joint
  positions/velocities, previous actions, and a phase clock — all scaled by
  the per-policy constants in the YAML.

## Roadmap

- [ ] Parameterize actuator gains and the shoulder index from a config file
      instead of constants
- [ ] Add a launch file for the ROS 2 node
- [ ] Support joystick teleop alongside `/cmd_vel`

## License

MIT — see [LICENSE](LICENSE).
