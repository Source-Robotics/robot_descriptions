# PAR6 in PD control

The same six arms as one folder up, with the gains the robot uses in PD control instead of its position control.
Each joint is a spring with a damper: the arm gives way when something pushes it, and friction leaves a joint a little
off its target. Meant for contact, handling and reinforcement learning.

```bash
python -m mujoco.viewer --mjcf=scene_msg.xml
```

The gains, what to send and how to set the same gains on the robot: [PD control](../docs/LIMITS_AND_POSES.md#pd-control).

The files are generated from the ones one folder up and use their `assets/`: keep the whole package together.
