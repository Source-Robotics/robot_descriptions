"""Build the pip package: one wheel with the ten model packages of a release.

    python -I tools/build_wheel.py      # after tools/package_models.py wrote the ZIPs to dist/

Writes `dist/source_robotics_descriptions-VERSION-py3-none-any.whl` (PyPI name
`source-robotics-descriptions`). tools/prepare_release.py calls `build` itself,
so a release needs no extra command.

The wheel is made FROM THE TEN MODEL ZIPS, not from the working tree: every
file of a ZIP goes in byte for byte, so `pip install` and a downloaded ZIP give
the same model. Inside the wheel:

    source_robotics_descriptions/
        __init__.py, ...                 tools/pip_support/source_robotics_descriptions/
        _version.py                      written here: the release's version
        urdf/<product>_description/...   <product>_urdf.zip, unchanged
        mujoco/<product>/...             <product>_mujoco.zip, unchanged
    source_robotics_descriptions-VERSION.dist-info/
        METADATA                         the PyPI page is tools/pip_support/README.md
        WHEEL, RECORD
        licenses/                        LICENSE, LICENSES/Apache-2.0.txt, ATTRIBUTION.md

The two MoveIt configurations are not in it: they are ROS packages, and a ROS
user takes the repository or the ZIPs.

Only the standard library is used, and the bytes are reproducible: fixed file
times and modes, sorted names, as tools/package_models.py does for the ZIPs.
After writing, the wheel is opened again and checked (`verify`).
"""

from pathlib import Path, PurePosixPath
import ast
import base64
import csv
import hashlib
import io
import json
import re
import zipfile

ROOT = Path(__file__).resolve().parents[1]
SUPPORT = Path(__file__).resolve().parent / 'pip_support'
DISTRIBUTION = 'source-robotics-descriptions'      # the name on PyPI
MODULE = 'source_robotics_descriptions'            # the name in `import`
SUMMARY = ('URDF and MuJoCo models of the Source Robotics PAR6 and PAROL6 arms, '
           'the MSG and SSG48 grippers and the RAFT leader arm')
LICENSE_EXPRESSION = 'CC-BY-4.0 AND Apache-2.0'    # models and documentation AND support code
LICENSE_FILES = ('LICENSE', 'LICENSES/Apache-2.0.txt', 'ATTRIBUTION.md')
KEYWORDS = 'URDF,MuJoCo,robot description,simulation,robot arm,robot gripper,robotics'
CLASSIFIERS = ('Intended Audience :: Developers', 'Intended Audience :: Science/Research',
               'Programming Language :: Python :: 3', 'Topic :: Scientific/Engineering')
PROJECT_URLS = (('Homepage', 'https://source-robotics.com/'),
                ('Repository', 'https://github.com/Source-Robotics/robot_descriptions'),
                ('Changelog', 'https://github.com/Source-Robotics/robot_descriptions/blob/main/CHANGELOG.md'))
REQUIRES_PYTHON = '>=3.8'
GROUPS = {'_urdf.zip': 'urdf', '_mujoco.zip': 'mujoco'}     # a model ZIP's ending -> its folder in the wheel
TEXT_SUFFIXES = {'.py', '.md', '.txt'}                       # support files: CRLF from a Windows checkout -> LF
FIXED_TIME = (1980, 1, 1, 0, 0, 0)                           # as the ZIPs: a checkout's file times change nothing


def wheel_name(version):
    """The wheel's file name for a version: pure Python, any platform."""
    return f'{MODULE}-{version}-py3-none-any.whl'


def module_products():
    """The products the Python module offers: PRODUCTS in its __init__.py, read without importing it."""
    tree = ast.parse((SUPPORT / MODULE / '__init__.py').read_text(encoding='utf-8'))
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, 'id', None) == 'PRODUCTS' for t in node.targets):
            return tuple(ast.literal_eval(node.value))
    raise ValueError('PRODUCTS is missing in the pip module')


def metadata(version):
    """The wheel's METADATA text (core metadata 2.4): the fields, then the PyPI page."""
    lines = ['Metadata-Version: 2.4', f'Name: {DISTRIBUTION}', f'Version: {version}', f'Summary: {SUMMARY}',
             'Author: Source Robotics', f'License-Expression: {LICENSE_EXPRESSION}']
    lines += [f'License-File: {name}' for name in LICENSE_FILES]
    lines += [f'Keywords: {KEYWORDS}']
    lines += [f'Classifier: {item}' for item in CLASSIFIERS]
    lines += [f'Project-URL: {label}, {url}' for label, url in PROJECT_URLS]
    lines += [f'Requires-Python: {REQUIRES_PYTHON}', 'Description-Content-Type: text/markdown']
    page = (SUPPORT / 'README.md').read_text(encoding='utf-8').replace('\r\n', '\n')
    return '\n'.join(lines) + '\n\n' + page


def model_files(dist, packages, version):
    """Yield (name in the wheel, bytes) for every file of every model ZIP, in a fixed order.

    `packages` is {ZIP file name: its one top folder} (prepare_release.PACKAGES). Raises ValueError for a ZIP that
    is not a URDF or MuJoCo model ZIP, holds a file outside its top folder, or is of another version.
    """
    for filename, package in sorted(packages.items()):
        group = next((folder for ending, folder in GROUPS.items() if filename.endswith(ending)), None)
        if group is None:
            raise ValueError(f'Not a URDF or MuJoCo model ZIP: {filename}')
        with zipfile.ZipFile(Path(dist) / filename) as archive:
            described = json.loads(archive.read(f'{package}/sim2bot.robot.json'))
            if described['packageVersion'] != version:
                raise ValueError(f'Archive version mismatch: {filename}')
            for info in sorted(archive.infolist(), key=lambda item: item.filename):
                if info.is_dir():
                    continue
                parts = PurePosixPath(info.filename).parts
                if '\\' in info.filename or parts[:1] != (package,) or '..' in parts or len(parts) < 2:
                    raise ValueError(f'File outside the package folder in {filename}: {info.filename}')
                yield f'{MODULE}/{group}/{info.filename}', archive.read(info)


def support_files(version):
    """Yield (name in the wheel, bytes) for the Python module, with its version file."""
    folder = SUPPORT / MODULE
    for path in sorted(folder.rglob('*')):
        if not path.is_file() or '__pycache__' in path.parts or path.suffix == '.pyc':
            continue
        data = path.read_bytes()
        if path.suffix in TEXT_SUFFIXES:
            data = data.replace(b'\r\n', b'\n')
        yield f'{MODULE}/{path.relative_to(folder).as_posix()}', data
    yield f'{MODULE}/_version.py', f"__version__ = '{version}'\n".encode('ascii')


def record_hash(data):
    """A file's hash as RECORD spells it: sha256, URL-safe base64 without padding."""
    return 'sha256=' + base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b'=').decode('ascii')


def build(dist, packages, version):
    """Write the wheel for `version` into `dist` from the model ZIPs there; return its path.

    Raises ValueError when the version is not plain numbers and dots, a ZIP is wrong (model_files), two files would
    get one name, or the ZIPs do not hold exactly the products the Python module offers. A build that fails leaves
    no wheel behind: it is written under another name and renamed after `verify`.
    """
    dist = Path(dist)
    if not re.fullmatch(r'[0-9]+(\.[0-9]+)*', version):
        raise ValueError(f'Version {version!r} is not numbers and dots: pip would rename or refuse it')
    target = dist / wheel_name(version)
    partial = dist / (target.name + '.part')
    try:
        count = write(partial, dist, packages, version)
        verify(partial, dist, packages)
    except BaseException:
        partial.unlink(missing_ok=True)
        raise
    partial.replace(target)
    print(f'Built {target.name}: {count} files, {target.stat().st_size} bytes.', flush=True)
    return target


def write(path, dist, packages, version):
    """Write the wheel's bytes to `path`; return the number of files in it. `build` checks and names it."""
    info_dir = f'{MODULE}-{version}.dist-info'
    wheel_text = ('Wheel-Version: 1.0\nGenerator: robot_descriptions tools/build_wheel.py\n'
                  'Root-Is-Purelib: true\nTag: py3-none-any\n')
    rows, seen = [], set()
    with zipfile.ZipFile(path, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=9) as output:

        def add(name, data, listed=True):
            if name in seen:
                raise ValueError(f'Two files with one name in the wheel: {name}')
            seen.add(name)
            entry = zipfile.ZipInfo(name, date_time=FIXED_TIME)
            entry.create_system = 3
            entry.external_attr = 0o100644 << 16
            output.writestr(entry, data, compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)
            rows.append((name, record_hash(data), len(data)) if listed else (name, '', ''))

        for name, data in support_files(version):
            add(name, data)
        for name, data in model_files(dist, packages, version):
            add(name, data)
        # (folder, package) of every model package now in the wheel, against what the module's functions look for
        described = {tuple(name.split('/')[1:3]) for name in seen
                     if name.count('/') == 3 and name.endswith('/sim2bot.robot.json')}
        expected = ({('urdf', f'{product}_description') for product in module_products()}
                    | {('mujoco', product) for product in module_products()})
        if described != expected:
            raise ValueError('The model ZIPs and the pip module name different products: '
                             f'{sorted(described ^ expected)}. Update PRODUCTS in tools/pip_support')
        add(f'{info_dir}/METADATA', metadata(version).encode('utf-8'))
        add(f'{info_dir}/WHEEL', wheel_text.encode('ascii'))
        for name in LICENSE_FILES:
            add(f'{info_dir}/licenses/{name}', (ROOT / name).read_bytes().replace(b'\r\n', b'\n'))
        # RECORD lists every file with its hash and size, and itself last with neither
        table = io.StringIO()
        writer = csv.writer(table, lineterminator='\n')
        writer.writerows(rows)
        writer.writerow((f'{info_dir}/RECORD', '', ''))
        add(f'{info_dir}/RECORD', table.getvalue().encode('utf-8'), listed=False)
    return len(rows)


def verify(wheel, dist, packages):
    """Open a written wheel again: its CRCs, its RECORD against every file, and every ZIP file against its copy.

    Raises ValueError on the first difference.
    """
    with zipfile.ZipFile(wheel) as archive:
        if archive.testzip() is not None:
            raise ValueError(f'Wheel CRC failure: {Path(wheel).name}')
        names = archive.namelist()
        record = next(name for name in names if name.endswith('.dist-info/RECORD'))
        rows = list(csv.reader(io.StringIO(archive.read(record).decode('utf-8'))))
        if sorted(row[0] for row in rows) != sorted(names) or len(set(names)) != len(names):
            raise ValueError('The wheel RECORD does not list exactly the files in the wheel')
        for name, digest, size in rows:
            if name == record:
                continue
            data = archive.read(name)
            if record_hash(data) != digest or str(len(data)) != size:
                raise ValueError(f'The wheel RECORD is wrong for {name}')
        for filename, package in packages.items():
            group = next(folder for ending, folder in GROUPS.items() if filename.endswith(ending))
            with zipfile.ZipFile(Path(dist) / filename) as source:
                for info in source.infolist():
                    if not info.is_dir() and source.read(info) != archive.read(f'{MODULE}/{group}/{info.filename}'):
                        raise ValueError(f'{info.filename} of {filename} differs in the wheel')


if __name__ == '__main__':
    import sys
    import xml.etree.ElementTree as ET

    # Also support Python's isolated (-I) mode: it leaves this folder out of the import path.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from prepare_release import PACKAGES

    build(ROOT / 'dist', PACKAGES, ET.parse(ROOT / 'urdf/par6_description/package.xml').findtext('version'))
