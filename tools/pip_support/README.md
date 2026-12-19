# Source Robotics robot descriptions

URDF and MuJoCo models of the Source Robotics **PAR6** and **PAROL6** arms, the
**MSG** and **SSG48** grippers and the **RAFT** leader arm, in one Python
package. Each model comes with its meshes, materials, collision geometry,
joints and mass properties.

These are the same files as the release ZIPs of
[Source-Robotics/robot_descriptions](https://github.com/Source-Robotics/robot_descriptions),
with the same version number.

## Install

```bash
pip install source-robotics-descriptions
```

The package holds data and a few path functions. It installs no robotics
library: open the files with the one you use.

## Use

```python
import source_robotics_descriptions as srd

srd.__version__                           # the description release, e.g. '3.1.0'
srd.package_dir('par6')                   # .../urdf/par6_description
srd.package_dir('par6', 'mujoco')         # .../mujoco/par6
srd.variants('par6')                      # ['flange', 'msg', 'msg-tpu-glue', ...]
srd.model_file('par6', 'msg')             # .../urdf/par6_description/par6_msg.urdf
srd.model_file('msg', 'solid', 'mujoco')  # .../mujoco/msg/scene_solid.xml
```

| Function | Returns |
| --- | --- |
| `package_dir(product, model_format='urdf')` | The folder of one model package. |
| `package_info(product, model_format='urdf')` | The package's own description (`sim2bot.robot.json`) as a dict. |
| `variants(product, model_format='urdf')` | The ids of its variants: an arm's end-effector configurations, a gripper's jaw options. |
| `model_file(product, variant=None, model_format='urdf')` | The model file of one variant; `None` = the package's default. |

Products: `par6`, `parol6`, `msg`, `ssg48`, `raft`. Formats: `urdf`, `mujoco`.
An unknown name raises `ValueError` with the valid ones.

A model file names its meshes by relative paths, so it works where it is
installed. Keep a package folder together: do not copy single files out of it.

MuJoCo example, with the `mujoco` package installed:

```python
import mujoco
import source_robotics_descriptions as srd

model = mujoco.MjModel.from_xml_path(str(srd.model_file('par6', 'msg', 'mujoco')))
```

## ROS

ROS users take the URDF packages from the repository or its release ZIPs, where
they are ordinary ROS packages. The optional MoveIt configurations are there
too; they are not in this Python package.

## License

Models, meshes, artwork and documentation: **CC BY 4.0**. The Python module and
the ROS support code inside the URDF packages: **Apache-2.0**. When you share
the models or adaptations, credit Source Robotics and link to the source and
the license, for example:

> Robot models by Source Robotics, https://github.com/Source-Robotics/robot_descriptions,
> CC BY 4.0, https://creativecommons.org/licenses/by/4.0/.
