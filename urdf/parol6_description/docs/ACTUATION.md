# Position actuation and open-loop hardware

Open-loop stepper control means that commanded step counts are not corrected
using measured joint position. It does not imply infinite mechanical stiffness.
Real steppers have finite torque and load-angle deflection, and can lose steps
or stall. A position servo in a simulator is an approximation of commanded
position tracking, not evidence that the real arm has a position PID loop.

## Current finite simulation settings

Both robots use PAR6's drive values, one set per joint (integrator `implicitfast`, time step 0.25 ms):

| Joint | Kp, Nm/rad | Kv, Nms/rad | Damping, Nms/rad | Friction loss, Nm | Torque limit, Nm |
| --- | --- | --- | --- | --- | --- |
| `base_joint` | 369.352 | 2.93079 | 0.081 | 0.202 | 4.21478 |
| `shoulder_joint` | 2299.44 | 8.62292 | 0.618 | 0.547 | 20.5759 |
| `elbow_joint` | 1082.25 | 4.8668 | 0.442 | 0.591 | 14.44 |
| `wrist_1_joint` | 35.1483 | 0.299293 | 0.01 | 0.12 | 1.7934 |
| `wrist_2_joint` | 16.8353 | 0.374117 | 0.041 | 0.104 | 1.7934 |
| `wrist_3_joint` | 194.978 | 0.897743 | 0.04 | 0.081 | 1.7214 |

The gains and torque limits follow PAR6's drive settings and the friction was
measured on PAR6 arms. They are not measured PAROL6 motor specifications.
The arm carries its own weight (`gravcomp`), as the robot's software does for PAR6.
A position actuator has no integral term: a joint sags under a payload by load / Kp.
What to send to the actuators, and PAR6's gains in PD control: LIMITS_AND_POSES.md.
Gripper actuators keep their separate existing settings.
No gains were increased solely because PAROL6 uses open-loop hardware.
For PAROL6 the user selected finite position control with torque limits as
the default.

For stiff, force-responsive simulation, tune finite Kp and actuator Kv per
joint, retain finite torque limits and test the timestep, loads and contacts.
A useful single-joint starting relation is Kv = 2*zeta*sqrt(Kp*J_eff), allowing
for existing passive damping; coupled-arm inertia varies with configuration.
Excessively large Kp is not a substitute for this check. MuJoCo 3.3 position
actuators support kp/kv and torque clamping; its documentation recommends an
implicit integrator when using actuator damping.

For exact commanded motion in a viewer, set the joint positions and call
`mj_forward` instead of advancing the arm with `mj_step`. This is kinematic
replay: its arm motion is prescribed and cannot establish realistic motor
torques or contact response. It is a separate application/viewer behavior.

The separate PAR6 motion application's jog tool already defaults to kinematic
placement when `--physics` is omitted. Its optional `--physics stiff` preset
overrides gains at runtime; it is not a calibrated PAROL6 actuator model or
a change to these package files. Model selection in that application is
separate from the frame convention and package actuation described here.

## URDF

Standard URDF describes joint structure, inertias, limits and passive damping and
friction, which the arm's joints have. Position PID gains belong in the selected simulator/controller
configuration, for example a ROS controller YAML file. A position-command
interface may prescribe positions directly, or a simulator adapter may implement
a finite servo. Therefore a URDF alone cannot promise a particular stiffness.
Large URDF damping only resists velocity; it does not create perfect tracking.

Sources: [MuJoCo 3.3 actuation](https://mujoco.readthedocs.io/en/3.3.0/XMLreference.html#actuator-position),
[ROS controller parameters](https://control.ros.org/rolling/doc/ros2_controllers/joint_trajectory_controller/doc/parameters.html),
[TI stepper feedback/stall reference](https://www.ti.com/lit/ug/tiducy6/tiducy6.pdf).
