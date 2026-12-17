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
- URDF holds position, speed and torque limits. It has no field for acceleration.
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
| J3 | 1082.25 | 4.8668 | 0.442 | 0.591 | 0.00186639 |
| J4 | 35.1483 | 0.299293 | 0.01 | 0.12 | 0.0000912 |
| J5 | 16.8353 | 0.374117 | 0.041 | 0.104 | 0.0000912 |
| J6 | 194.978 | 0.897743 | 0.04 | 0.081 | 0.00015 |

The gains come from the robot's drive settings and the friction from measurements. The armature is an estimate. Two differences from the real arm remain:

- A position actuator has no integral term, so a joint sags by load / kp. That is below 1° without a payload, most on J5.
- Send smooth targets. A sudden jump of the target hits the torque limit and the joint overshoots.

## For maintainers

The values live in `source/dynamics/arm_limits_and_poses.json` in the
[authoring repository](https://github.com/Source-Robotics/robot_descriptions). `tools/import_arm_limits.py` refreshes
that file from an RCB-Runtime checkout and `tools/apply_arm_limits.py` writes it into all 24 models. Run
`tools/build_moveit_support.py` after it. The tables on this page are checked against the file by the tests.
