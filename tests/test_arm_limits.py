"""PAR6 and PAROL6 carry one shared set of joint limits, drive values and named poses, in every format."""
import json
import math
import re
import xml.etree.ElementTree as ET

import pytest

from apply_arm_limits import PROFILES, ROOT, apply_native, apply_urdf, load

ARM = load()
DATA = json.loads((ROOT/'source/dynamics/arm_limits_and_poses.json').read_text(encoding='utf-8'))
MODELS = [(family, profile) for family in DATA['applies_to'] for profile in PROFILES]


def files(family, profile):
    return (ROOT/f'urdf/{family}_description/{family}_{profile}.urdf', ROOT/f'mujoco/{family}/{family}_{profile}.xml')


@pytest.mark.parametrize('family,profile', MODELS)
def test_saved_models_are_what_the_shared_file_says(family, profile):
    for path, change in zip(files(family, profile), (apply_urdf, apply_native)):
        root = ET.parse(path).getroot()
        before = ET.canonicalize(ET.tostring(root), strip_text=True)
        change(root, ARM)
        assert ET.canonicalize(ET.tostring(root), strip_text=True) == before, path.name


@pytest.mark.parametrize('family,profile', MODELS)
def test_urdf_joints_have_real_limits(family, profile):
    root = ET.parse(files(family, profile)[0]).getroot()
    for i, name in enumerate(ARM['joints']):
        joint = root.find(f'joint[@name="{name}"]')
        limit = {key: float(value) for key, value in joint.find('limit').attrib.items()}
        assert joint.get('type') == 'revolute'
        assert limit['lower'] < 0. < limit['upper']
        assert limit['effort'] == DATA['torque_limits_nm'][i] > 0.
        assert limit['velocity'] == DATA['velocity_limits_rad_s'][i] > 0.


@pytest.mark.parametrize('family,profile', MODELS)
def test_compiled_mujoco_model_has_the_limits_drives_and_keyframes(family, profile):
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(files(family, profile)[1].with_name(f'scene_{profile}.xml')))
    drive = DATA['position_actuator']
    for i, name in enumerate(ARM['joints']):
        joint, actuator = model.joint(name), model.actuator(name.replace('_joint', '_actuator'))
        bounds = pytest.approx([ARM['lower'][i], ARM['upper'][i]])
        assert joint.limited[0] and list(joint.range) == bounds and list(actuator.ctrlrange) == bounds
        torque = DATA['torque_limits_nm'][i]
        assert list(actuator.forcerange) == pytest.approx([-torque, torque])
        assert actuator.gainprm[0] == pytest.approx(drive['kp_nm_per_rad'][i])
        assert -actuator.biasprm[2] == pytest.approx(drive['kv_nm_s_per_rad'][i])
        assert joint.damping[0] == pytest.approx(drive['damping_nm_s_per_rad'][i])
        assert joint.frictionloss[0] == pytest.approx(drive['frictionloss_nm'][i])
        assert joint.armature[0] == pytest.approx(drive['armature_kg_m2'][i])
    assert [model.key(i).name for i in range(model.nkey)] == list(ARM['poses'])
    for name, angles in ARM['poses'].items():
        assert list(model.key(name).qpos[:6]) == pytest.approx(angles)
        assert list(model.key(name).ctrl[:6]) == pytest.approx(angles)
        assert not model.key(name).qpos[6:].any()


@pytest.mark.parametrize('family,profile', MODELS)
def test_every_named_pose_holds_in_mujoco(family, profile):
    """with the real torque limits and gains the arm stays at each pose and touches nothing"""
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(files(family, profile)[1]))
    data = mujoco.MjData(model)
    for name in ARM['poses']:
        mujoco.mj_resetDataKeyframe(model, data, model.key(name).id)
        for _ in range(int(1./model.opt.timestep)):
            mujoco.mj_step(model, data)
        sag = max(abs(math.degrees(now-then)) for now, then in zip(data.qpos[:6], model.key(name).qpos[:6]))
        assert sag < 1.5, (name, sag)
        assert data.ncon == 0, name


def test_named_poses_are_inside_the_soft_limits_and_those_inside_the_stops():
    for name, angles in ARM['poses'].items():
        for low, angle, high in zip(ARM['lower'], angles, ARM['upper']):
            assert low <= angle <= high, name
    soft, stops = DATA['soft_limits_rad'], DATA['mechanical_limits_rad']
    assert all(a < b for a, b in zip(stops[0], soft[0])) and all(a > b for a, b in zip(stops[1], soft[1]))
    assert ARM['poses']['dh_reference'] == ARM['poses']['home'] == [0.]*6


@pytest.mark.parametrize('family', DATA['applies_to'])
def test_pose_file_beside_the_urdf(family):
    saved = json.loads((ROOT/f'urdf/{family}_description/config/named_poses.json').read_text(encoding='utf-8'))
    assert saved['unit'] == 'rad'
    assert saved['poses'] == {name: dict(zip(ARM['joints'], angles)) for name, angles in ARM['poses'].items()}


def numbers(text):
    return [float(value) for value in re.findall(r'-?\d+(?:\.\d+)?', text)]


def test_the_documentation_tables_show_the_shared_values():
    rows = {}
    for line in (ROOT/'docs/LIMITS_AND_POSES.md').read_text(encoding='utf-8').splitlines():
        cells = [cell.strip() for cell in line.strip('|').split('|')]
        if line.startswith('| J') and cells[0] != 'Joint':
            rows.setdefault(cells[0], []).append(cells[1:])
        elif line.startswith('| `') and cells[0].strip('`') in ARM['poses']:
            name = cells[0].strip('`')
            assert [numbers(cell)[0] for cell in cells[1:7]] == pytest.approx(
                [math.degrees(angle) for angle in ARM['poses'][name]], abs=.01), name
            rows[name] = True
    assert set(ARM['poses']) <= set(rows)
    drive = DATA['position_actuator']
    for i, joint in enumerate(ARM['joints']):
        limits, values = rows[f'J{i+1}']
        assert limits[0].strip('`') == joint
        assert numbers(limits[1]) == pytest.approx([math.degrees(ARM['lower'][i]), math.degrees(ARM['upper'][i])], abs=.01)
        assert numbers(limits[3])[0] == pytest.approx(math.degrees(DATA['velocity_limits_rad_s'][i]), abs=.5)
        assert numbers(limits[4])[0] == DATA['acceleration_limits_rad_s2'][i]
        assert numbers(limits[5])[0] == pytest.approx(DATA['torque_limits_nm'][i], abs=.005)
        assert [float(value) for value in values] == pytest.approx([drive[key][i] for key in (
            'kp_nm_per_rad', 'kv_nm_s_per_rad', 'damping_nm_s_per_rad', 'frictionloss_nm', 'armature_kg_m2')])
