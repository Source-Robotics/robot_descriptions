# Current model status

[All documentation](README.md)

## Available now

Both arms, standalone MSG/SSG48, every maintained tool/jaw option, visual colors,
branding, collision geometry, dimensioned drawings and portable downloads are
available. Arm link masses/COM/inertias use the captured RCB reference. The
user-reported flange and electric-gripper masses are applied.

Joint limits, speeds, torques, drive values and named poses come from the robot
and are the same on PAR6 and PAROL6: [limits and poses](LIMITS_AND_POSES.md).

## Physical data still to confirm

| Item | Status |
| --- | --- |
| Mechanical stops of J5 | Not measured. The soft limits stay more than 30° inside the values on the limits page. |
| PAROL6's torque, friction and drive gains | Not measured. PAROL6 uses PAR6's values, because the arms are mechanically the same. |
| Gripper speed and effort limits in URDF | Still zero placeholders on the electric grippers. |
| Motor rotor inertia | The robot's own estimate, not measured. |
| PAR6 in PD control (`mujoco/par6/pd/`) | Compared with one real arm around standby, without a payload: [limits and poses](LIMITS_AND_POSES.md#pd-control). Not compared at other poses, with a payload or with a second arm. |
| Tool COM and inertia | Measured total/moving masses do not yet supply verified CAD mass distributions for every tool/jaw option. |
| Jaw gripping points | Confirm a contact/grasp target for each jaw option; existing operational TCPs are retained for compatibility. |
| Pneumatic gripper | Its 195 g total and actuation data remain estimates. |
| Fixed-base mass | Assembly scope remains unresolved; lower priority for fixed-base arm torque calculations. |

The [measured-data file](../source/dynamics/physical_measurements.json) records
what was supplied. [Dynamics reports](../reports/dynamics/README.md) explain
the comparisons. [Jaw-frame notes](../reports/grippers/grasp_frames.md) describe
the proposed measured grasp centers; those proposed frames are not installed.

## Deferred integration work

ROS 2 and MoveIt packages are implemented and tested in Linux CI. User-side
Linux testing and an RCB real-hardware connection are deferred.
