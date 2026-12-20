"""Write the shared arm limits, drive values and named poses into every PAR6 and PAROL6 model.

Reads source/dynamics/arm_limits_and_poses.json (tools/import_arm_limits.py refreshes it). Standard library only, and
running it twice changes nothing. build.py runs it; tools/build_moveit_support.py then follows the URDF files.
build_pd() makes PAR6's MuJoCo models with PD control, mujoco/par6/pd/, from the finished ones.
"""

from pathlib import Path
import json
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/'source/dynamics/arm_limits_and_poses.json'
REFERENCE = ROOT/'source/dynamics/rcb_reference.json'
PROFILES = ('flange', 'msg', 'msg_tpu_glue', 'ssg48', 'ssg48_stock', 'pneumatic')
# PD control only: MuJoCo's own dry friction lets a joint creep under a push smaller than its friction, and with PD's soft
# springs that showed (up to 0.33 deg RMS against the drive's exact loop; 0.016 with this). These are the stiffest MuJoCo
# takes, at 2 ms steps; with a longer step it uses two of those. The position models keep MuJoCo's own: they have no integral, the
# real drives do, and the creep stands in for it (2026-12-20, against a recording of the arm).
PD_FRICTION = {'solreffriction': '0.004 1', 'solimpfriction': '0.9999 0.9999'}

# Position control needs short steps (s): since MuJoCo 3.5 an actuator at its torque limit has no implicit damping, and a joint can
# then shake if the step is longer than 2 * inertia / kv. That is 0.347 ms for J6 with the bare flange, 0.49 with the pneumatic
# gripper (2026-12-20). PD's limit is 2.08 ms: it keeps MuJoCo's own 2 ms.
POSITION_STEP, PD_STEP = '0.00025', '0.002'


def load():
    """The shared values with every angle in the models' own convention (rad, 1e-6 resolution)."""
    data = json.loads(SOURCE.read_text(encoding='utf-8'))
    offset = json.loads(REFERENCE.read_text(encoding='utf-8'))['rcb_from_mj_offset_rad']

    def model_angles(values):
        return [round(value-zero, 6)+0. for value, zero in zip(values, offset, strict=True)]

    poses = {'home': [0.]*6, **{name: model_angles(values) for name, values in data['named_poses_rad'].items()}}
    return {'joints': data['joint_names'],
            'lower': model_angles(data['soft_limits_rad'][0]), 'upper': model_angles(data['soft_limits_rad'][1]),
            'velocity': data['velocity_limits_rad_s'], 'acceleration': data['acceleration_limits_rad_s2'],
            'effort': data['torque_limits_nm'], 'actuator': data['position_actuator'], 'pd': data['pd_actuator'],
            'poses': poses}


def text(*values):
    return ' '.join(format(value, '.10g') for value in values)


def apply_urdf(root, arm):
    for i, name in enumerate(arm['joints']):
        joint = root.find(f'joint[@name="{name}"]')
        joint.set('type', 'revolute')
        limit = joint.find('limit')
        limit.attrib.clear()
        limit.attrib.update(lower=text(arm['lower'][i]), upper=text(arm['upper'][i]),
                            effort=text(arm['effort'][i]), velocity=text(arm['velocity'][i]))
        friction = joint.find('dynamics')
        if friction is None:
            friction = ET.Element('dynamics')
            joint.insert(list(joint).index(limit)+1, friction)
        friction.attrib.update(damping=text(arm['actuator']['damping_nm_s_per_rad'][i]),
                               friction=text(arm['actuator']['frictionloss_nm'][i]))


def apply_native(root, arm):
    drive = arm['actuator']
    root.find('option').set('timestep', POSITION_STEP)
    # The robot always feeds forward the torque that holds its own weight, tool included. Here that torque is part of the
    # joint's actuator torque, and their sum stays inside the torque limit.
    for body in root.find(f'.//joint[@name="{arm["joints"][0]}"]/..').iter('body'):
        body.set('gravcomp', '1')
    for i, name in enumerate(arm['joints']):
        bounds = text(arm['lower'][i], arm['upper'][i])
        joint = root.find(f'.//joint[@name="{name}"]')
        actuator = root.find(f'actuator/position[@joint="{name}"]')
        for element in (joint, actuator):
            for key in ('class', 'limited', 'range', 'ctrlrange'):
                element.attrib.pop(key, None)
        joint.attrib.update(range=bounds, armature=text(drive['armature_kg_m2'][i]),
                            damping=text(drive['damping_nm_s_per_rad'][i]),
                            frictionloss=text(drive['frictionloss_nm'][i]), actuatorgravcomp='true',
                            actuatorfrcrange=text(-arm['effort'][i], arm['effort'][i]))
        actuator.attrib.update(kp=text(drive['kp_nm_per_rad'][i]), kv=text(drive['kv_nm_s_per_rad'][i]),
                               ctrlrange=bounds, forcerange=text(-arm['effort'][i], arm['effort'][i]))
    # The arm's old shared class: every joint now carries its own values.
    defaults = root.find('default')
    old = defaults.find('default[@class="Y"]') if defaults is not None else None
    if old is not None:
        defaults.remove(old)
        if len(defaults) == 0:
            root.remove(defaults)
    # The base is a body of its own and its bearing overlaps the shoulder's by 9 mm. Left in, that contact brakes J1
    # with more than its real torque.
    # MuJoCo wraps each part in a convex hull. Those of the upper arm and wrist 1 meet with the elbow folded past about
    # 130 deg and stopped J3 at 137 deg of its 196; the parts themselves never come closer than 8 mm.
    contact = root.find('contact')
    for one, other in (('base_link', 'shoulder_link'), ('upper_arm_link', 'wrist_1_link')):
        if contact.find(f'exclude[@body1="{one}"]') is None:
            ET.SubElement(contact, 'exclude', body1=one, body2=other)
    # The fingers stay as the model's own "home" keyframe has them (open).
    keyframe = root.find('keyframe')
    home = keyframe.find('key[@name="home"]')
    fingers, grip = (home.get(key).split()[6:] for key in ('qpos', 'ctrl'))
    for key in list(keyframe):
        keyframe.remove(key)
    for name, angles in arm['poses'].items():
        ET.SubElement(keyframe, 'key', name=name, qpos=' '.join([text(*angles), *fingers]),
                      ctrl=' '.join([text(*angles), *grip]))


def apply_pd(root, arm):
    """A finished model -> the same arm in PD control, for a folder one level down (pd/)."""
    root.set('model', root.get('model')+'_PD')
    root.find('compiler').set('meshdir', '../assets')
    root.find('option').set('timestep', PD_STEP)
    for texture in root.iterfind('asset/texture[@file]'):
        texture.set('file', '../'+texture.get('file'))
    for i, name in enumerate(arm['joints']):
        root.find(f'.//joint[@name="{name}"]').attrib.update(PD_FRICTION)
        root.find(f'actuator/position[@joint="{name}"]').attrib.update(
            kp=text(arm['pd']['kp_nm_per_rad'][i]), kv=text(arm['pd']['kv_nm_s_per_rad'][i]))


def rewrite(path, change, arm, output=None):
    tree = ET.parse(path)
    change(tree.getroot(), arm)
    ET.indent(tree, space='  ')
    tree.write(output or path, encoding='utf-8', xml_declaration=True)


def pose_file(arm):
    return {'unit': 'rad', 'angles': 'URDF joint angles, the same as in the MuJoCo models',
            'poses': {name: dict(zip(arm['joints'], angles, strict=True)) for name, angles in arm['poses'].items()}}


def build():
    arm = load()
    for family in ('par6', 'parol6'):
        urdf, native = ROOT/f'urdf/{family}_description', ROOT/f'mujoco/{family}'
        for profile in PROFILES:
            rewrite(urdf/f'{family}_{profile}.urdf', apply_urdf, arm)
            rewrite(native/f'{family}_{profile}.xml', apply_native, arm)
        (urdf/'config/named_poses.json').write_text(json.dumps(pose_file(arm), indent=2)+'\n',
                                                    encoding='utf-8', newline='\n')
        for package in (urdf, native):
            shutil.copyfile(ROOT/'docs/LIMITS_AND_POSES.md', package/'docs/LIMITS_AND_POSES.md')
    print('Applied the shared limits, drive values and named poses to 24 PAR6 and PAROL6 models.', flush=True)


PD_README = '''# PAR6 in PD control

The same six arms as one folder up, with the gains the robot uses in PD control instead of its position control.
Each joint is a spring with a damper: the arm gives way when something pushes it, and friction leaves a joint a little
off its target. Meant for contact, handling and reinforcement learning.

```bash
python -m mujoco.viewer --mjcf=scene_msg.xml
```

The gains, what to send and how to set the same gains on the robot: [PD control](../docs/LIMITS_AND_POSES.md#pd-control).

The files are generated from the ones one folder up and use their `assets/`: keep the whole package together.
'''


def build_pd():
    """PAR6's models in PD control, from the finished ones (colours applied). PAROL6's motors have no such mode."""
    arm, package = load(), ROOT/'mujoco/par6'
    (package/'pd').mkdir(exist_ok=True)
    for profile in PROFILES:
        rewrite(package/f'par6_{profile}.xml', apply_pd, arm, package/f'pd/par6_{profile}.xml')
        scene = (package/f'scene_{profile}.xml').read_text(encoding='utf-8').replace(' scene">', ' PD scene">', 1)
        (package/f'pd/scene_{profile}.xml').write_text(scene, encoding='utf-8', newline='\n')
    (package/'pd/README.md').write_text(PD_README, encoding='utf-8', newline='\n')
    print("Wrote PAR6's six MuJoCo models in PD control.", flush=True)


if __name__ == '__main__':
    build()
    build_pd()
