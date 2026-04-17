# nishanth_cartesian_admittance_controller

A real-time **Cartesian admittance controller** with **force-adaptive variable
damping**, implemented as a C++ `ros2_control` `ControllerInterface` plugin.
Designed for the UR3e but works with any 6-DOF arm that exposes
position/velocity state interfaces, a joint velocity command interface, and a
wrist force/torque sensor through a `force_torque_sensor_broadcaster`.

> **Status:** v0.1 — 3-DOF translation compliance, shipping. v0.2 roadmap
> below covers 6-DOF SE(3) and per-axis adaptive damping.

## Why variable damping?

The upstream `ros2_controllers/admittance_controller` is excellent but uses a
**fixed damping matrix**. Picking a single damping value is a compromise:

- **Too low** → robot feels floppy; small forces cause runaway motion, making
  contact transitions and hand-guiding feel unstable.
- **Too high** → robot feels glued; users have to push hard, which is
  uncomfortable and defeats the point of compliance.

This controller **ramps damping with the applied force magnitude**, giving a
"soft first touch, firm under load" feel that is useful for collaborative
lift-and-place, hand guiding, and contact transitions:

```
  M · a_cart  +  D(‖f‖) · v_cart  +  K · (x − x_ref)  =  f_ext

  with  D_eff = clamp( D_nominal + k_force · ‖f‖ ,  D_min ,  D_max )
```

Setting `stiffness = 0` gives pure admittance (free-drift under force);
setting `stiffness > 0` adds a virtual spring pulling the TCP back to the
reference pose captured at activation.

## Architecture

```
  +---------------------------+
  |  force_torque_sensor      |  state_interfaces: force.{x,y,z}
  |  _broadcaster (UR driver) |                    torque.{x,y,z}
  +---------------------------+
               │
               ▼
  +---------------------------+          +---------------------------+
  |  CartesianAdmittance      |          |  joint_state_broadcaster  |
  |  Controller               | ◄────────│  position/velocity        |
  |  (this package, C++)      |          +---------------------------+
  |                           |
  |  • KDL FK + Jacobian      |          command_interfaces:
  |  • Wrench LPF + deadband  ├─────────►  <joint>/velocity
  |  • Variable D(‖f‖)        |
  |  • DLS J⁺  → q̇            |          (replaces forward_velocity_controller)
  +---------------------------+
```

The update loop is **allocation-free** on the hot path: KDL solvers,
`JntArray`, `Jacobian`, and all Eigen buffers are sized once in `on_configure`.
All publishing uses `realtime_tools::RealtimePublisher` with `trylock()`, so a
slow subscriber never blocks the controller.

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select nishanth_cartesian_admittance_controller --symlink-install
source install/setup.bash
```

Dependencies (all in a standard ROS 2 Humble `ros-desktop` + `ros2-control`
install): `controller_interface`, `hardware_interface`, `pluginlib`,
`realtime_tools`, `generate_parameter_library`, `kdl_parser`, `orocos_kdl`,
`urdf`, `Eigen3`.

## Run

```bash
# Terminal 1 — your UR bringup (sim or hardware):
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e ...

# Terminal 2 — load the controller inactive:
ros2 launch nishanth_cartesian_admittance_controller cartesian_admittance.launch.py

# Terminal 3 — swap it in for forward_velocity_controller:
ros2 control switch_controllers \
    --deactivate forward_velocity_controller \
    --activate   cartesian_admittance_controller
```

Push on the TCP (or publish a synthetic wrench onto the FT state interface in
a test harness) and the arm will move in the direction of the force. Ramp
`k_force` in `config/cartesian_admittance.yaml` to feel the adaptive damping
kick in.

## Parameters

Defined via `generate_parameter_library` — full schema in
[`src/nishanth_cartesian_admittance_controller_parameters.yaml`](src/nishanth_cartesian_admittance_controller_parameters.yaml).
Runtime values are re-read on every update tick via
`param_listener_->is_old()`, so you can retune live without restarting the
controller.

| Parameter                             | Units   | Purpose |
|---------------------------------------|---------|---------|
| `admittance.mass`                     | kg      | Virtual inertia per Cartesian axis |
| `admittance.damping`                  | N·s/m   | Nominal damping (floor for adaptive mode) |
| `admittance.stiffness`                | N/m     | `0` ⇒ pure admittance; `>0` ⇒ spring toward `x_ref` |
| `adaptive_damping.enable`             | bool    | Toggle the variable-damping law |
| `adaptive_damping.k_force`            | N·s/m/N | Damping gain vs. force magnitude |
| `adaptive_damping.{d_min, d_max}`     | N·s/m   | Clamp on the effective damping |
| `wrench_filter.cutoff_hz`             | Hz      | First-order LPF on the wrench |
| `wrench_filter.force_deadband`        | N       | Per-axis deadband (post-filter) |
| `limits.max_cartesian_linear_velocity`| m/s     | Cap on TCP linear speed |
| `limits.max_joint_velocity`           | rad/s   | Per-joint cap |
| `limits.jacobian_damping`             | —       | DLS λ for J⁺ (avoids singularity blow-up) |

## Published topics

- `~/cartesian_pose` — `geometry_msgs/PoseStamped` (TCP pose in base frame)
- `~/wrench_filtered` — `geometry_msgs/WrenchStamped` (post-filter,
  post-deadband force in base frame)

## Safety

This controller does **not** implement ISO/TS 15066 safety monitoring
(speed-and-separation monitoring, power-and-force limiting, hand-guiding
supervision). Those belong in a separate safety layer that can deactivate
this controller or clamp its velocity command when limits are breached.

Always run this behind a supervisor that enforces your application's safety
requirements before exposing a real operator to it.

## Benchmarks

Target measurement plan (to be filled after hardware bring-up): pin the
`controller_manager` thread to `SCHED_FIFO` priority 80, record `period.seconds()`
and wall-time deltas around `update()` for 60 s at 500 Hz, compare against the
same admittance law implemented as a Python node.

| Metric                               | Python node | C++ plugin (this pkg) |
|--------------------------------------|-------------|------------------------|
| Mean update loop time                | _TBD_       | _TBD_                  |
| 99th percentile jitter               | _TBD_       | _TBD_                  |
| Allocations per update               | many        | 0                      |
| Control cycle end-to-end force→cmd   | _TBD_       | _TBD_                  |

## Roadmap

**v0.1 (shipped):**
- [x] 3-DOF translation compliance
- [x] Force-adaptive variable damping (uniform on ‖f‖)
- [x] First-order wrench LPF + hard deadband
- [x] Damped-least-squares Jacobian pseudo-inverse
- [x] RT-safe update loop (no allocation on hot path)
- [x] `generate_parameter_library` schema with live runtime updates
- [x] Diagnostic publishers (pose, filtered wrench)

**v0.2 (planned):**
- [ ] 6-DOF SE(3) compliance with quaternion log-map orientation error
- [ ] Per-axis adaptive damping (`D_eff[i] = D0[i] + k·|f_i|`)
- [ ] Smooth (transition-zone) deadband
- [ ] Mode-switching damping matrix (e.g., lower D during explicit guiding)

**v0.3 (stretch):**
- [ ] Chainable mode — accept reference pose input from MoveIt Servo / teleop
- [ ] Null-space posture optimisation
- [ ] GitHub Actions CI: build + lint + unit test
- [ ] gtest harness with synthetic wrench → expected joint velocity

## License

Apache-2.0 — see `package.xml`.
