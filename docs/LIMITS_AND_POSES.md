# Joint limits, speeds, torques and named poses

PAR6 and PAROL6 share one set of limits and poses. Every tool profile uses it, in MuJoCo, URDF and MoveIt.
PAROL6 has the same mechanics as PAR6, so it takes the same values. They were measured on PAR6 arms. PAROL6's motors
run open loop, so its torque, gains and friction are PAR6's and are not measured on a PAROL6.

Angles on this page are the models' joint angles. All zeros is the DH reference pose.

## Limits

| Joint | Name in the models | Soft limits | Mechanical stops | Top speed | Acceleration | Torque |
| --- | --- | --- | --- | --- | --- | --- |
| J1 | `base_joint` | -163° to 164° | -168.7° / 169.4° | 180°/s | 10 rad/s² | 4.21 Nm |
| J2 | `shoulder_joint` | -46° to 82° | -51.9° / 87.5° | 90°/s | 6 rad/s² | 20.58 Nm |
| J3 | `elbow_joint` | -66° to 196° | -71.4° / none | 100°/s | 8 rad/s² | 14.44 Nm |
| J4 | `wrist_1_joint` | -150° to 145° | -155.3° / 150.6° | 441°/s | 20 rad/s² | 1.79 Nm |
| J5 | `wrist_2_joint` | -96° to 91° | -128.6° / 129.6° (not measured) | 441°/s | 15 rad/s² | 1.79 Nm |
| J6 | `wrist_3_joint` | -190° to 190° | none, the cable limits it | 225°/s | 45 rad/s² | 1.72 Nm |

- The models stop at the **soft limits**, the range the robot itself allows. The mechanical stops are here for reference.
- The robot's own program also keeps the arm from hitting itself. Joint limits alone do not.
- URDF holds position, speed and torque limits, and each joint's damping and friction (`<dynamics>`, the same values as in
  MuJoCo below). It has no field for acceleration, gains or the motor's inertia.
- MuJoCo holds position and torque limits. It has no joint speed limit, so limit the speed of the targets you send.

## Named poses

| Pose | J1 | J2 | J3 | J4 | J5 | J6 | What it is |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `standby` | 0° | -15° | -15° | 0° | -40° | 0° | The ready pose: gripper down, room to move |
| `park` | 0° | -44° | -64° | 0° | -30° | 0° | Folded, where the arm rests when it is switched off |
| `dh_reference` | 0° | 0° | 0° | 0° | 0° | 0° | The zero pose of the DH table |
| `master` | 90° | 0° | 0° | 0° | 0° | 0° | Where the calibration screws hold the joints |
| `home` | 0° | 0° | 0° | 0° | 0° | 0° | Same as `dh_reference`, kept for existing programs |

Where to find them:

| Format | Where |
| --- | --- |
| MuJoCo | Keyframes. In the viewer, pick one under *Simulation > Key* and press *Load key* |
| MoveIt 2 | Named states of the `arm` group |
| URDF | `config/named_poses.json` in the description package, because a URDF file cannot hold poses |

```python
import mujoco

model = mujoco.MjModel.from_xml_path("par6/scene_msg.xml")
data = mujoco.MjData(model)
mujoco.mj_resetDataKeyframe(model, data, model.key("standby").id)
mujoco.mj_forward(model, data)
```

## Robot angles and model angles

The robot's program counts three joints from a different zero. Add the offset to get the robot's angle:

| | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| Robot angle = model angle + | 0° | -90° | 180° | 0° | 0° | 180° |

`standby` is `[0, -105, 165, 0, -40, 180]` on the robot.

## MuJoCo drive values

Real torque limits only work with real gains and friction, so all of them changed together. Each arm joint has its own:

| Joint | kp (Nm/rad) | kv (Nm·s/rad) | Damping (Nm·s/rad) | Friction loss (Nm) | Armature (kg·m²) |
| --- | --- | --- | --- | --- | --- |
| J1 | 369.352 | 2.93079 | 0.081 | 0.202 | 0.000417792 |
| J2 | 2299.44 | 8.62292 | 0.618 | 0.547 | 0.006375 |
| J3 | 1082.25 | 4.8668 | 0.442 | 0.591 | 0.00333986 |
| J4 | 35.1483 | 0.299293 | 0.01 | 0.12 | 0.0000912 |
| J5 | 16.8353 | 0.374117 | 0.009 | 0.12 | 0.0000912 |
| J6 | 194.978 | 0.897743 | 0.04 | 0.081 | 0.00015 |

The gains come from the robot's drive settings and the friction from measurements. The armature is an estimate.

### Time step

These files step at 0.25 ms (`<option timestep="0.00025">`), the ones in `pd/` at 2 ms. The wrist is light and its gains are high:
with a longer step and MuJoCo 3.5 or newer, J6 can shake after its target jumps, for seconds or for ever. One core of a PC still runs
the arm 15 to 40 times faster than real time.

- Count time, not steps. For a new target every 20 ms: `steps = round(0.02 / model.opt.timestep)`.
- In a scene of your own (`MjSpec.attach`), set `timestep="0.00025"` and `integrator="implicitfast"` there. An attached arm takes the
  scene's settings, not its own.

### The arm carries its own weight

The robot always adds the torque that holds its own weight, gripper included. The models do the same: every moving body has
`gravcomp="1"`, and that torque counts as motor torque, inside the joint's limit.

- Do not add a gravity torque yourself: the arm would carry its weight twice.
- What the gripper picks up is not included. The joints sag under it by load / kp.
- For an arm without this: `model.body_gravcomp[:] = 0`.

### What to send

The robot's drives get a target position and a target speed. A MuJoCo position actuator takes one number, so put the speed
into it:

```python
kp = model.actuator_gainprm[:6, 0]
kv = -model.actuator_biasprm[:6, 2]
data.ctrl[:6] = target + kv / kp * target_speed   # rad, rad/s
```

With the target position alone, every joint trails a moving target by kv / kp seconds. Compared with a recording of a real
PAR6 (position control, 144 joint moves at 10 to 100 % speed, no payload), the simulated joints are off by this much, RMS:

| Sent to the model | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| Target position | 0.15° | 0.06° | 0.10° | 0.38° | 0.75° | 0.29° |
| Target position and speed | 0.05° | 0.03° | 0.05° | 0.19° | 0.33° | 0.10° |

- MuJoCo cuts the sum off at the joint's limits, so close to a limit the speed has less effect.
- Send smooth targets. A sudden jump of the target hits the torque limit and the joint overshoots.
- A position actuator has no integral term. The robot's drives have one, and it makes up most of the difference that is left.

## PD control

PAR6 can also run its drives in PD control: each joint is a spring with a damper and gives way when something pushes it. It is
meant for contact, handling and reinforcement learning. The MuJoCo package has the six arms with those gains in `pd/`:

| Joint | Stiffness kp (Nm/rad) | Damping kv (Nm·s/rad) |
| --- | --- | --- |
| J1 | 11.9869 | 2.93079 |
| J2 | 80.0015 | 6.94624 |
| J3 | 60.105 | 3.11475 |
| J4 | 4.9982 | 0.294804 |
| J5 | 4.9982 | 0.317251 |
| J6 | 5.0124 | 0.149624 |

```bash
python -m mujoco.viewer --mjcf=par6/pd/scene_msg.xml
```

The robot (RCB runtime 5.0.0 or newer) takes the same two numbers in the same units, so a gain found in simulation goes to
the arm as it is. It accepts a stiffness from 0.1 to 2 times the one in the table.

```python
robot.set_joint_stiffness(3, 60.105, 3.11475)   # J3: stiffness, damping

# programs (move_joints, move_linear, ...)
robot.set_exec_control_mode("pd")

# a real-time stream, such as a trained policy
robot.rti_connect(rate_hz=50)
robot.rti_set_control_mode("pd")                # after every rti_connect(), before rti_claim()
robot.rti_claim()
```

**A stream has its own switch.** `set_exec_control_mode()` does not reach it, and every `rti_connect()` goes back to position
control. Without `rti_set_control_mode("pd")` the policy runs on an arm about 30 times stiffer on J1.

The same gains act the same only when the same things are sent with them:

- **Speed.** A program on the robot, and a stream with its rate limiter on, send each joint's target speed too: use the line
  from *What to send*. With the target position alone the damping brakes every movement and the joints trail by kv / kp:
  0.24 s on J1, 0.03 s on J6.
- **Friction.** In PD control the robot also adds the torque each joint's friction takes at the target speed. The models do
  not. Add it with `data.qfrc_applied`, or switch it off on the robot (`robot.rti_set_dynamics_ff("off")`, streams only).
- **Acceleration.** The robot also adds the torque the planned acceleration takes (inertia and Coriolis). The same call switches
  that off for a stream.
- **At rest** nothing makes up for friction: a joint stops anywhere within friction / kp of its target, 0.4° to 1.4° with the
  friction in these files and several degrees on a joint that rubs more.

For training:

- Friction differs from arm to arm. Multiply each joint's `frictionloss` by its own random factor. A starting suggestion, from the
  few arms measured so far:

  | J1 | J2 | J3 | J4 | J5 | J6 |
  | --- | --- | --- | --- | --- | --- |
  | 0.8 to 1.7 | 0.9 to 1.4 | 0.8 to 2.5 | 0.6 to 1.5 | 0.8 to 4 | 0.8 to 2 |

- Keep the time step of the files in `pd/`, 2 ms. Steps of 4 to 5 ms are less exact, and the pneumatic gripper's fingers shake there.
- Keep targets inside the joint limits. The robot ends a stream that sends one outside; the model only cuts it off.
- With the speed in the command, J1 brakes late when a move ends within a few degrees of its limit, because MuJoCo cuts the
  command off there. `model.actuator_ctrllimited[:6] = 0` removes that; then limit your targets yourself.

Compared with recordings of a real PAR6 in PD control (one arm with the MSG gripper, no payload, 192 joint moves around standby at
10 to 100 % speed), the joints of `pd/par6_msg.xml` are off by this much, RMS. The model got the target position and speed as
above, and on `data.qfrc_applied` the friction and acceleration torques the robot added in those moves.

| Friction in the file | J1 | J2 | J3 | J4 | J5 | J6 |
| --- | --- | --- | --- | --- | --- | --- |
| The package's | 0.23° | 0.04° | 0.15° | 0.48° | 1.22° | 0.30° |
| That arm's own | 0.21° | 0.04° | 0.13° | 0.46° | 0.62° | 0.20° |

- For scale: the real joints were 0.29°, 0.09°, 0.16°, 0.51°, 1.35° and 0.28° from their own targets, the simulated ones 0.11°,
  0.06°, 0.07°, 0.13°, 0.34° and 0.08°. The model follows its target more closely than a real arm does.
- PD control has no integral. A joint is off by the torque nobody supplied, divided by its stiffness: on J4 to J6, 0.01 Nm is 0.1°.
  So friction that differs from these files' shows at once. That arm's J5 took 0.23 Nm where the files have 0.12 Nm. With the
  friction measured on that arm in the same recordings (the second row), J5's gap halves.
- J4's gap has a steady part of 0.33°, about 0.03 Nm, that friction does not explain.

With the same gains, targets and torques, these models stay within 0.02° RMS on J1 to J3 and 0.07° on J4 to J6 of an exact
simulation of PAR6's drives (the same moves, 2 ms steps). PAROL6's motors have no PD control, so its package has no `pd/` folder.

## For maintainers

The values live in `source/dynamics/arm_limits_and_poses.json` in the
[authoring repository](https://github.com/Source-Robotics/robot_descriptions). `tools/import_arm_limits.py` refreshes
that file from an RCB-Runtime checkout and `tools/apply_arm_limits.py` writes it into all 24 models and makes PAR6's
`pd/` folder from them. Run `tools/build_moveit_support.py` after it. The tables on this page are checked against the file by the tests.
