"""Write the shared arm limits, drive values and named poses into every PAR6 and PAROL6 model.

Reads source/dynamics/arm_limits_and_poses.json (tools/import_arm_limits.py refreshes it). Standard library only, and
running it twice changes nothing. build.py runs it; tools/build_moveit_support.py then follows the URDF files.
"""

from pathlib import Path
import json
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT/'source/dynamics/arm_limits_and_poses.json'
REFERENCE = ROOT/'source/dynamics/rcb_reference.json'
PROFILES = ('flange', 'msg', 'msg_tpu_glue', 'ssg48', 'ssg48_stock', 'pneumatic')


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
            'effort': data['torque_limits_nm'], 'actuator': data['position_actuator'], 'poses': poses}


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


def apply_native(root, arm):
    drive = arm['actuator']
    for i, name in enumerate(arm['joints']):
        bounds = text(arm['lower'][i], arm['upper'][i])
        joint = root.find(f'.//joint[@name="{name}"]')
        actuator = root.find(f'actuator/position[@joint="{name}"]')
        for element in (joint, actuator):
            for key in ('class', 'limited', 'range', 'ctrlrange'):
                element.attrib.pop(key, None)
        joint.attrib.update(range=bounds, armature=text(drive['armature_kg_m2'][i]),
                            damping=text(drive['damping_nm_s_per_rad'][i]),
                            frictionloss=text(drive['frictionloss_nm'][i]))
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
    contact = root.find('contact')
    if contact.find('exclude[@body1="base_link"]') is None:
        ET.SubElement(contact, 'exclude', body1='base_link', body2='shoulder_link')
    # The fingers stay as the model's own "home" keyframe has them (open).
    keyframe = root.find('keyframe')
    home = keyframe.find('key[@name="home"]')
    fingers, grip = (home.get(key).split()[6:] for key in ('qpos', 'ctrl'))
    for key in list(keyframe):
        keyframe.remove(key)
    for name, angles in arm['poses'].items():
        ET.SubElement(keyframe, 'key', name=name, qpos=' '.join([text(*angles), *fingers]),
                      ctrl=' '.join([text(*angles), *grip]))


def rewrite(path, change, arm):
    tree = ET.parse(path)
    change(tree.getroot(), arm)
    ET.indent(tree, space='  ')
    tree.write(path, encoding='utf-8', xml_declaration=True)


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


if __name__ == '__main__':
    build()
