"""PAR6 and PAROL6 carry one shared set of joint limits, drive values and named poses, in every format."""
import json
import math
import re
import xml.etree.ElementTree as ET

import pytest

from apply_arm_limits import PROFILES, ROOT, apply_native, apply_pd, apply_urdf, load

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
        friction = joint.findall('dynamics')
        assert len(friction) == 1
        assert float(friction[0].get('damping')) == DATA['position_actuator']['damping_nm_s_per_rad'][i] > 0.
        assert float(friction[0].get('friction')) == DATA['position_actuator']['frictionloss_nm'][i] > 0.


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
        assert sag < .01, (name, sag)  # it carries its own weight
        assert data.ncon == 0, name


@pytest.mark.parametrize('family,profile', MODELS)
def test_the_arm_carries_its_weight_inside_the_torque_limits(family, profile):
    """the tool included, as motor torque; nothing else in the model is held up, and the standalone grippers are not"""
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(files(family, profile)[1]))
    data = mujoco.MjData(model)
    moving = [i for i in range(1, model.nbody) if model.body_weldid[i] != 0]
    assert all(model.body_gravcomp[i] == 1. for i in moving) and model.body_gravcomp.sum() == len(moving)
    data.qpos[:] = model.key('standby').qpos
    data.ctrl[:] = model.key('standby').ctrl
    mujoco.mj_forward(model, data)
    assert list(data.qfrc_actuator[:6]) == pytest.approx(list(data.qfrc_bias[:6]), abs=1e-9)
    assert abs(data.qfrc_bias[1]) > .5  # J2 does carry something there
    data.ctrl[:6] += .5  # every joint pushed to its limit: position and gravity torque together stay inside it
    mujoco.mj_forward(model, data)
    for i in range(6):
        assert abs(data.qfrc_actuator[i]) <= DATA['torque_limits_nm'][i]+1e-9


ARMS = sorted(path.relative_to(ROOT).as_posix() for path in (
    *(ROOT/'mujoco').glob('par*6/par*6_*.xml'), *(ROOT/'mujoco/par6/pd').glob('par6_*.xml')))


@pytest.mark.parametrize('path', ARMS)
def test_the_elbow_folds_to_its_limit_with_contacts_on(path):
    """The hulls of the upper arm and wrist 1 met at 137 deg, where the parts themselves are 8 mm apart."""
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(ROOT/path))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key('standby').id)
    start, goal = data.qpos[2], model.jnt_range[2, 1]-math.radians(2)
    while data.time < 3.:
        data.ctrl[2] = start+(goal-start)*min(1, data.time/2)
        mujoco.mj_step(model, data)
    assert data.qpos[2] == pytest.approx(goal, abs=math.radians(1))


@pytest.mark.parametrize('path', ARMS)
def test_the_wrist_comes_to_rest_after_a_jump_of_its_target(path):
    """With 2 ms steps J6 of the position models shook for ever; with 0.5 ms the bare flange still did for 10 s and more after a
    jump of about 0.6 or 1.9 deg. MuJoCo 3.5 and newer show it, 3.3.0 does not: models.yml runs this file on both."""
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(ROOT/path))
    data = mujoco.MjData(model)
    for jump in (.55, -.7, 1, 1.6, -1.9, 2, -3, 4, 10, 30, -60):
        mujoco.mj_resetDataKeyframe(model, data, model.key('standby').id)
        data.ctrl[5] += math.radians(jump)
        mujoco.mj_step(model, data, nstep=round(2./model.opt.timestep))
        fastest = 0.
        for _ in range(40):
            mujoco.mj_step(model, data)
            fastest = max(fastest, *abs(data.qvel[:6]))
        assert fastest < .02, (jump, fastest)


@pytest.mark.parametrize('path', ARMS)
def test_the_time_step_is_short_enough_for_every_joint(path):
    """the reason for the test above, on every MuJoCo version: at its torque limit a joint can swing back and forth from step to
    step only if the step is longer than 2 * inertia / kv"""
    mujoco = pytest.importorskip('mujoco')
    import numpy as np
    model = mujoco.MjModel.from_xml_path(str(ROOT/path))
    data = mujoco.MjData(model)
    rng, unit, inverse = np.random.default_rng(0), np.eye(model.nv), np.zeros((model.nv, model.nv))
    longest = np.inf
    for angles in (model.key('standby').qpos[:6], *rng.uniform(*model.jnt_range[:6].T, (300, 6))):
        data.qpos[:6] = angles
        mujoco.mj_forward(model, data)
        mujoco.mj_solveM(model, data, inverse, unit)
        longest = min(longest, *(-2/np.diag(inverse)[:6]/model.actuator_biasprm[:6, 2]))
    assert model.opt.timestep < longest


def test_tools_taken_from_the_arm_do_not_carry_themselves():
    paths = [*(ROOT/'mujoco/msg').glob('*.xml'), *(ROOT/'mujoco/ssg48').glob('*.xml'), *(ROOT/'mujoco').glob('par*6/bench/*.xml')]
    assert len(paths) > 16
    assert not [path.name for path in paths if 'gravcomp' in path.read_text(encoding='utf-8')]


PD = ROOT/'mujoco/par6/pd'


@pytest.mark.parametrize('profile', PROFILES)
def test_pd_models_are_the_position_models_with_the_pd_gains(profile):
    root = ET.parse(ROOT/f'mujoco/par6/par6_{profile}.xml').getroot()
    apply_pd(root, ARM)
    saved = ET.parse(PD/f'par6_{profile}.xml').getroot()
    assert ET.canonicalize(ET.tostring(root), strip_text=True) == ET.canonicalize(ET.tostring(saved), strip_text=True)
    mujoco = pytest.importorskip('mujoco')
    plain, model = (mujoco.MjModel.from_xml_path(str(folder/f'scene_{profile}.xml')) for folder in (PD.parent, PD))
    for i, name in enumerate(ARM['joints']):
        actuator = model.actuator(name.replace('_joint', '_actuator'))
        assert actuator.gainprm[0] == -actuator.biasprm[1] == pytest.approx(DATA['pd_actuator']['kp_nm_per_rad'][i])
        assert -actuator.biasprm[2] == pytest.approx(DATA['pd_actuator']['kv_nm_s_per_rad'][i])
    assert (plain.opt.timestep, model.opt.timestep) == (.00025, .002)
    for field in ('body_mass', 'body_inertia', 'body_gravcomp', 'dof_armature', 'dof_damping', 'dof_frictionloss', 'jnt_range',
                  'jnt_actfrcrange', 'actuator_forcerange', 'actuator_ctrlrange', 'key_qpos', 'geom_rgba', 'geom_contype'):
        assert (getattr(plain, field) == getattr(model, field)).all(), field


def test_pd_is_par6s_alone():
    assert {path.name for path in PD.glob('*.xml')} == {f'{kind}_{profile}.xml' for kind in ('par6', 'scene') for profile in PROFILES}
    assert not (ROOT/'mujoco/parol6/pd').exists()


def test_a_pd_joint_is_a_spring_that_sticks():
    """pushed past its friction it gives way by the rest / stiffness; pushed less it stays, within .05 deg after 5 s (with
    MuJoCo's own soft friction J4 would be 1.1 deg off)"""
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(PD/'par6_flange.xml'))
    drive, friction = DATA['pd_actuator'], DATA['position_actuator']['frictionloss_nm']
    for i in range(6):
        for share, moves in ((.8, False), (3., True)):
            data = mujoco.MjData(model)
            mujoco.mj_resetDataKeyframe(model, data, model.key('standby').id)
            data.qfrc_applied[i] = share*friction[i]
            for _ in range(2500):
                mujoco.mj_step(model, data)
            off = data.qpos[i]-model.key('standby').qpos[i]
            expected = (share-1.)*friction[i]/drive['kp_nm_per_rad'][i] if moves else 0.
            assert off == pytest.approx(expected, abs=math.radians(.05)), (i+1, share)


def test_the_speed_in_the_target_takes_the_lag_away():
    """the documented line: ctrl = target + kv / kp * speed"""
    mujoco = pytest.importorskip('mujoco')
    model = mujoco.MjModel.from_xml_path(str(ROOT/'mujoco/par6/par6_flange.xml'))
    ratio = -model.actuator_biasprm[:6, 2]/model.actuator_gainprm[:6, 0]
    start, speed, lag = model.key('standby').qpos, .3, {}
    for sent in (0., 1.):
        data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, data, model.key('standby').id)
        while data.time < 1.:
            target = start[:6]+speed*data.time
            data.ctrl[:6] = target+sent*ratio*speed
            mujoco.mj_step(model, data)
        lag[sent] = target+speed*model.opt.timestep-data.qpos[:6]
    for i in range(6):
        assert lag[0.][i]-lag[1.][i] == pytest.approx(ratio[i]*speed, rel=.02), i+1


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
        limits, values, pd = rows[f'J{i+1}']
        assert limits[0].strip('`') == joint
        assert numbers(limits[1]) == pytest.approx([math.degrees(ARM['lower'][i]), math.degrees(ARM['upper'][i])], abs=.01)
        assert numbers(limits[3])[0] == pytest.approx(math.degrees(DATA['velocity_limits_rad_s'][i]), abs=.5)
        assert numbers(limits[4])[0] == DATA['acceleration_limits_rad_s2'][i]
        assert numbers(limits[5])[0] == pytest.approx(DATA['torque_limits_nm'][i], abs=.005)
        assert [float(value) for value in values] == pytest.approx([drive[key][i] for key in (
            'kp_nm_per_rad', 'kv_nm_s_per_rad', 'damping_nm_s_per_rad', 'frictionloss_nm', 'armature_kg_m2')])
        assert [float(value) for value in pd] == pytest.approx(
            [DATA['pd_actuator'][key][i] for key in ('kp_nm_per_rad', 'kv_nm_s_per_rad')])
