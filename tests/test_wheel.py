"""The pip package: tools/build_wheel.py makes one wheel from the ten model ZIPs of a release."""
import base64
import csv
import hashlib
import importlib
import io
import json
import sys
import zipfile

import pytest

from build_wheel import (DISTRIBUTION, GROUPS, LICENSE_EXPRESSION, LICENSE_FILES, MODULE, ROOT, SUPPORT, build,
                         module_products, verify, wheel_name)
from prepare_release import PACKAGES

VERSION = '9.8.7'


def group_of(filename):
    return next(folder for ending, folder in GROUPS.items() if filename.endswith(ending))


def model_zips(dist, version=VERSION, packages=PACKAGES, year=2001):
    """Small model ZIPs shaped like the real ones: the description file with two variants, two model files and one
    mesh whose name needs quoting in a CSV. `year` is the ZIP entries' own date."""
    dist.mkdir(parents=True, exist_ok=True)
    for filename, package in packages.items():
        suffix = 'xml' if group_of(filename) == 'mujoco' else 'urdf'
        described = {'name': package, 'category': 'arm', 'packageVersion': version, 'license': 'CC-BY-4.0',
                     'entry': f'b.{suffix}', 'variants': [{'id': 'a', 'label': 'A', 'entry': f'a.{suffix}'},
                                                          {'id': 'b', 'label': 'B', 'entry': f'b.{suffix}'}]}
        files = {'sim2bot.robot.json': json.dumps(described).encode(),
                 f'a.{suffix}': f'<a of="{package}"/>'.encode(), f'b.{suffix}': f'<b of="{package}"/>'.encode(),
                 'meshes/part, one.stl': bytes(range(256)) + package.encode()}
        with zipfile.ZipFile(dist / filename, 'w') as archive:
            for name, data in files.items():
                archive.writestr(zipfile.ZipInfo(f'{package}/{name}', date_time=(year, 2, 3, 4, 5, 6)), data)
    return dist


def record_rows(archive):
    record = f'{MODULE}-{VERSION}.dist-info/RECORD'
    return record, list(csv.reader(io.StringIO(archive.read(record).decode('utf-8'))))


def test_wheel_holds_every_zip_file_unchanged_under_its_format_folder(tmp_path):
    dist = model_zips(tmp_path / 'dist')
    wheel = build(dist, PACKAGES, VERSION)
    assert wheel == dist / wheel_name(VERSION) == dist / f'{MODULE}-{VERSION}-py3-none-any.whl'
    expected = {f'{MODULE}/_version.py'}
    expected |= {f'{MODULE}/{path.relative_to(SUPPORT / MODULE).as_posix()}'
                 for path in (SUPPORT / MODULE).rglob('*') if path.is_file() and '__pycache__' not in path.parts}
    info_dir = f'{MODULE}-{VERSION}.dist-info'
    expected |= {f'{info_dir}/{name}' for name in ('METADATA', 'WHEEL', 'RECORD')}
    expected |= {f'{info_dir}/licenses/{name}' for name in LICENSE_FILES}
    with zipfile.ZipFile(wheel) as archive:
        for filename in PACKAGES:
            with zipfile.ZipFile(dist / filename) as source:
                assert len(source.namelist()) == 4
                for member in source.namelist():
                    name = f'{MODULE}/{group_of(filename)}/{member}'
                    assert archive.read(name) == source.read(member)
                    expected.add(name)
        assert set(archive.namelist()) == expected and len(archive.namelist()) == len(expected)
        assert archive.read(f'{MODULE}/_version.py') == f"__version__ = '{VERSION}'\n".encode()
        assert archive.read(f'{MODULE}/__init__.py') == (SUPPORT / MODULE / '__init__.py').read_bytes().replace(
            b'\r\n', b'\n')
    assert not list(dist.glob('*.part'))


def test_wheel_record_lists_every_file_with_its_own_hash_and_size(tmp_path):
    wheel = build(model_zips(tmp_path / 'dist'), PACKAGES, VERSION)
    with zipfile.ZipFile(wheel) as archive:
        record, rows = record_rows(archive)
        assert sorted(row[0] for row in rows) == sorted(archive.namelist())
        assert rows[-1] == [record, '', '']
        assert f'{MODULE}/urdf/par6_description/meshes/part, one.stl' in [row[0] for row in rows]
        for name, digest, size in rows[:-1]:
            data = archive.read(name)
            # worked out here, not with the builder's own function
            want = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode('ascii').rstrip('=')
            assert digest == f'sha256={want}' and size == str(len(data))


def test_wheel_metadata_is_valid_and_names_the_release(tmp_path):
    reader = pytest.importorskip('packaging.metadata')
    wheel = build(model_zips(tmp_path / 'dist'), PACKAGES, VERSION)
    info_dir = f'{MODULE}-{VERSION}.dist-info'
    with zipfile.ZipFile(wheel) as archive:
        parsed = reader.Metadata.from_email(archive.read(f'{info_dir}/METADATA'), validate=True)
        assert parsed.name == DISTRIBUTION == 'source-robotics-descriptions'
        assert str(parsed.version) == VERSION
        assert str(parsed.license_expression) == LICENSE_EXPRESSION == 'CC-BY-4.0 AND Apache-2.0'
        assert list(parsed.license_files) == list(LICENSE_FILES)
        assert parsed.description_content_type == 'text/markdown'
        assert 'pip install source-robotics-descriptions' in parsed.description
        assert parsed.description == (SUPPORT / 'README.md').read_text(encoding='utf-8')
        for name in LICENSE_FILES:
            assert archive.read(f'{info_dir}/licenses/{name}') == (ROOT / name).read_bytes().replace(b'\r\n', b'\n')
        tags = archive.read(f'{info_dir}/WHEEL').decode('ascii').splitlines()
        assert 'Wheel-Version: 1.0' in tags and 'Root-Is-Purelib: true' in tags and 'Tag: py3-none-any' in tags


def test_installed_module_finds_packages_variants_and_model_files(tmp_path):
    wheel = build(model_zips(tmp_path / 'dist'), PACKAGES, VERSION)
    site = tmp_path / 'site'
    with zipfile.ZipFile(wheel) as archive:
        archive.extractall(site)
    sys.path.insert(0, str(site))
    try:
        module = importlib.import_module(MODULE)
        assert module.__version__ == VERSION
        assert module.PRODUCTS == module_products() and module.FORMATS == ('urdf', 'mujoco')
        assert module.package_dir('par6') == site / MODULE / 'urdf' / 'par6_description'
        assert module.package_dir('msg', 'mujoco') == site / MODULE / 'mujoco' / 'msg'
        for product in module.PRODUCTS:
            for model_format in module.FORMATS:
                assert module.package_dir(product, model_format).is_dir()
                assert module.package_info(product, model_format)['packageVersion'] == VERSION
                assert module.variants(product, model_format) == ['a', 'b']
                assert module.model_file(product, model_format=model_format).is_file()
        assert module.model_file('par6').name == 'b.urdf'                       # None = the package's own default
        assert module.model_file('par6', 'a').read_text() == '<a of="par6_description"/>'
        assert module.model_file('raft', 'a', 'mujoco') == site / MODULE / 'mujoco' / 'raft' / 'a.xml'
        assert module.model_file('raft', 'b', 'mujoco').read_text() == '<b of="raft"/>'
        with pytest.raises(ValueError, match='one of par6, parol6, msg, ssg48, raft'):
            module.package_dir('other_arm')
        with pytest.raises(ValueError, match='one of urdf, mujoco'):
            module.package_dir('par6', 'sdf')
        with pytest.raises(ValueError, match='one of a, b'):
            module.model_file('par6', 'c')
    finally:
        sys.path.remove(str(site))
        for name in [name for name in sys.modules if name == MODULE or name.startswith(MODULE + '.')]:
            del sys.modules[name]


def test_wheel_bytes_depend_only_on_the_packaged_files(tmp_path):
    first = build(model_zips(tmp_path / 'one', year=2001), PACKAGES, VERSION)
    second = build(model_zips(tmp_path / 'two', year=2020), PACKAGES, VERSION)
    assert (tmp_path / 'one/par6_urdf.zip').read_bytes() != (tmp_path / 'two/par6_urdf.zip').read_bytes()
    assert first.read_bytes() == second.read_bytes()


def test_wheel_rejects_a_zip_of_another_version_and_leaves_no_file(tmp_path):
    dist = model_zips(tmp_path / 'dist')
    model_zips(dist, version='9.8.6', packages={'ssg48_mujoco.zip': 'ssg48'})
    with pytest.raises(ValueError, match='Archive version mismatch: ssg48_mujoco.zip'):
        build(dist, PACKAGES, VERSION)
    assert not list(dist.glob('*.whl')) and not list(dist.glob('*.part'))


@pytest.mark.parametrize('member', ['elsewhere/model.urdf', 'par6_description/../escaped.urdf', 'loose.urdf'])
def test_wheel_rejects_a_file_outside_its_package_folder(tmp_path, member):
    dist = model_zips(tmp_path / 'dist')
    with zipfile.ZipFile(dist / 'par6_urdf.zip', 'a') as archive:
        archive.writestr(member, 'x')
    with pytest.raises(ValueError, match='File outside the package folder in par6_urdf.zip'):
        build(dist, PACKAGES, VERSION)
    assert not list(dist.glob('*.whl')) and not list(dist.glob('*.part'))


def test_wheel_rejects_products_the_module_does_not_offer(tmp_path):
    fewer = {name: package for name, package in PACKAGES.items() if not name.startswith('raft_')}
    with pytest.raises(ValueError, match='name different products'):
        build(model_zips(tmp_path / 'fewer', packages=fewer), fewer, VERSION)
    more = dict(PACKAGES)
    more.update({'new_urdf.zip': 'new_description', 'new_mujoco.zip': 'new'})
    with pytest.raises(ValueError, match='name different products'):
        build(model_zips(tmp_path / 'more', packages=more), more, VERSION)
    with pytest.raises(ValueError, match='Not a URDF or MuJoCo model ZIP: par6_moveit_config.zip'):
        build(model_zips(tmp_path / 'dist'), dict(PACKAGES, **{'par6_moveit_config.zip': 'par6_moveit_config'}),
              VERSION)


@pytest.mark.parametrize('version', ['v9.8.7', '9.8.7-beta', '9.8.7.dev1', ''])
def test_wheel_rejects_a_version_pip_would_rename(tmp_path, version):
    with pytest.raises(ValueError, match='not numbers and dots'):
        build(model_zips(tmp_path / 'dist', version=version), PACKAGES, version)


def test_verify_catches_a_file_that_differs_from_its_record_or_its_zip(tmp_path):
    dist = model_zips(tmp_path / 'dist')
    wheel = build(dist, PACKAGES, VERSION)
    verify(wheel, dist, PACKAGES)
    target = f'{MODULE}/mujoco/msg/a.xml'

    def rewritten(path, change_record):
        with zipfile.ZipFile(wheel) as source, zipfile.ZipFile(path, 'w') as output:
            record, rows = record_rows(source)
            for name in source.namelist():
                data = b'<changed/>' if name == target else source.read(name)
                if name == record and change_record:
                    table = io.StringIO()
                    for row in rows:
                        if row[0] == target:
                            digest = base64.urlsafe_b64encode(hashlib.sha256(b'<changed/>').digest()).decode().rstrip('=')
                            row = [target, f'sha256={digest}', str(len(b'<changed/>'))]
                        csv.writer(table, lineterminator='\n').writerow(row)
                    data = table.getvalue().encode('utf-8')
                output.writestr(name, data)
        return path

    with pytest.raises(ValueError, match='RECORD is wrong for ' + target):
        verify(rewritten(tmp_path / 'stale_record.whl', False), dist, PACKAGES)
    with pytest.raises(ValueError, match='msg/a.xml of msg_mujoco.zip differs in the wheel'):
        verify(rewritten(tmp_path / 'other_bytes.whl', True), dist, PACKAGES)


def test_module_offers_exactly_the_released_products():
    products = module_products()
    assert {f'{product}_urdf.zip': f'{product}_description' for product in products} | {
        f'{product}_mujoco.zip': product for product in products} == PACKAGES


@pytest.mark.parametrize('package', list(PACKAGES.values()))
def test_real_packages_have_what_the_module_reads(package):
    """the module's functions read 'entry' and each variant's 'id' and 'entry' from sim2bot.robot.json"""
    folder = ROOT / ('urdf' if package.endswith('_description') else 'mujoco') / package
    described = json.loads((folder / 'sim2bot.robot.json').read_text(encoding='utf-8'))
    assert (folder / described['entry']).is_file()
    ids = [variant['id'] for variant in described['variants']]
    assert ids and len(set(ids)) == len(ids)
    for variant in described['variants']:
        assert (folder / variant['entry']).is_file()


def test_release_tool_starts_in_isolated_mode_as_the_workflow_runs_it():
    """`python -I` leaves the script's folder out of the import path: prepare_release must still find build_wheel"""
    import subprocess
    result = subprocess.run([sys.executable, '-I', '-B', str(ROOT / 'tools/prepare_release.py'), '--help'],
                            capture_output=True, text=True, cwd=ROOT.parent)
    assert result.returncode == 0, result.stderr
    assert 'usage: prepare_release.py' in result.stdout


def test_release_workflow_uploads_the_wheel_to_pypi_only_when_switched_on():
    workflow = (ROOT / '.github/workflows/models.yml').read_text(encoding='utf-8')
    job = workflow[workflow.index('\n  pypi:\n'):]
    job = job[:job.index('\n  testpypi:\n')]
    assert "startsWith(github.ref, 'refs/tags/v') && vars.PYPI_PUBLISH == 'true'" in job
    assert 'needs: [release]' in job and 'id-token: write' in job and 'environment: pypi' in job
    assert f'cp artifact/{MODULE}-*.whl upload/' in job and 'packages-dir: upload' in job
    assert 'password' not in job and 'secrets.' not in job              # trusted publishing: no stored token
    trial = workflow[workflow.index('\n  testpypi:\n'):]
    assert "github.event_name == 'workflow_dispatch' && inputs.testpypi" in trial
    assert 'repository-url: https://test.pypi.org/legacy/' in trial and 'secrets.' not in trial
