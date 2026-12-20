"""Explicitly refresh the arm's limits, named poses and drive values from an RCB checkout.

Writes source/dynamics/arm_limits_and_poses.json, which PAR6 and PAROL6 share. Normal builds never read RCB.
Review the resulting data diff, then run tools/apply_arm_limits.py.
"""

from pathlib import Path
import argparse
import hashlib
import json
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT/'source/dynamics/arm_limits_and_poses.json'
SOURCES = ('robots/PAR6.xml', 'robots/PAR6_actuators.json')


def rounded(values):
    return [float(f'{value:.6g}') for value in values]


def capture(rcb_root, date):
    rcb_root = Path(rcb_root).resolve()
    robot = ET.parse(rcb_root/SOURCES[0]).getroot()
    actuators = json.loads((rcb_root/SOURCES[1]).read_text(encoding='utf-8'))
    joints = [element for element in robot.iter() if element.find('software_joint_limit_negative') is not None]
    if len(joints) != 6 or actuators['joint_count'] != 6:
        raise ValueError('Expected six arm joints in both RCB files')

    def per_joint(tag):
        return [float(joint.findtext(tag)) for joint in joints]

    drive = actuators['joints']
    speed_gain = drive['speed_gain_nm_s_per_rad']
    # A position actuator's equivalent of the drive's position + speed loops; its speed integral adds stiffness.
    stiffness = [kv*position+integral for kv, position, integral in
                 zip(speed_gain, drive['position_gain_per_s'], drive['speed_integral_nm_per_rad'])]
    poses = {pose.get('name'): [float(value) for value in pose.text.split()]
             for pose in robot.iter('pose') if pose.get('name')}
    poses['park'] = [float(value) for value in next(robot.iter('park_pose')).text.split()]
    poses['master'] = per_joint('calibration_screw_rad')
    return {
        'schema_version': 1, 'captured_date': date, 'upstream': 'RCB-Runtime',
        'upstream_files_sha256': {name: hashlib.sha256((rcb_root/name).read_bytes()).hexdigest() for name in SOURCES},
        'applies_to': ['par6', 'parol6'],
        'status': 'Measured on PAR6 arms. PAROL6 shares the mechanics and uses the same values by decision; '
                  'its motors run open loop, so its drive gains, friction and torque are not measured.',
        'angle_convention': 'Robot (RCB) joint angles. Model angle = robot angle - rcb_from_mj_offset_rad '
                            'in rcb_reference.json.',
        'joint_names': actuators['model_joint_names'],
        'soft_limits_rad': [per_joint('software_joint_limit_negative'), per_joint('software_joint_limit_positive')],
        'mechanical_limits_rad': [per_joint('joint_limit_negative'), per_joint('joint_limit_positive')],
        'velocity_limits_rad_s': per_joint('joint_velocity_limit'),
        'acceleration_limits_rad_s2': per_joint('joint_acceleration_limit'),
        'torque_limits_nm': rounded(drive['torque_limit_nm']),
        'position_actuator': {
            'kp_nm_per_rad': rounded(stiffness), 'kv_nm_s_per_rad': rounded(speed_gain),
            'armature_kg_m2': rounded(drive['armature_kgm2']),
            'damping_nm_s_per_rad': rounded(drive['friction_viscous_nm_s']),
            'frictionloss_nm': rounded(drive['friction_coulomb_nm'])},
        # The same drives in PD control: a spring with a damper at each joint, no integral.
        'pd_actuator': {'kp_nm_per_rad': rounded(drive['pd_stiffness_nm_per_rad']),
                        'kv_nm_s_per_rad': rounded(drive['pd_damping_nm_s_per_rad'])},
        'named_poses_rad': {name: poses[name] for name in ('standby', 'park', 'dh_reference', 'master')},
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rcb-root', required=True, help='RCB-Runtime checkout')
    parser.add_argument('--date', required=True, help='Capture date, YYYY-MM-DD')
    args = parser.parse_args()
    OUTPUT.write_text(json.dumps(capture(args.rcb_root, args.date), indent=2)+'\n', encoding='utf-8', newline='\n')
    print('Wrote', OUTPUT.relative_to(ROOT))
