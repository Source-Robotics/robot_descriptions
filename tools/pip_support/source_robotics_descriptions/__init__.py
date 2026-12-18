"""Source Robotics robot descriptions, installed with pip.

The same URDF and MuJoCo model packages as the release ZIPs of
https://github.com/Source-Robotics/robot_descriptions, in one Python package:

    pip install source-robotics-descriptions

    import source_robotics_descriptions as srd

    srd.__version__                           # '3.0.0', the description release
    srd.package_dir('par6')                   # .../urdf/par6_description
    srd.package_dir('par6', 'mujoco')         # .../mujoco/par6
    srd.variants('par6')                      # ['flange', 'msg', 'msg-tpu-glue', ...]
    srd.model_file('par6', 'msg')             # .../urdf/par6_description/par6_msg.urdf
    srd.model_file('msg', 'solid', 'mujoco')  # .../mujoco/msg/scene_solid.xml

Every function returns a path on disk (`pathlib.Path`) or plain data, and loads
no robotics library: open the file with the one you use. A model package keeps
its meshes next to its model files, addressed by relative paths, so a model
file works where it is installed. Do not move single files out of a package.

Products: 'par6' and 'parol6' (arms, each with six end-effector variants),
'msg' and 'ssg48' (standalone grippers), 'raft' (the leader arm for
teleoperation). Formats: 'urdf' and 'mujoco'.

Models and meshes: CC BY 4.0. This module and the ROS support code inside the
URDF packages: Apache-2.0.
"""
from __future__ import annotations

import json
from pathlib import Path

from ._version import __version__

__all__ = ['__version__', 'PRODUCTS', 'FORMATS', 'package_dir', 'package_info', 'variants', 'model_file']

PRODUCTS = ('par6', 'parol6', 'msg', 'ssg48', 'raft')
FORMATS = ('urdf', 'mujoco')

_ROOT = Path(__file__).resolve().parent


def package_dir(product: str, model_format: str = 'urdf') -> Path:
    """The folder of one model package.

    Args:
        product: one of PRODUCTS: 'par6', 'parol6', 'msg', 'ssg48' or 'raft'.
        model_format: 'urdf' (the default) or 'mujoco'.

    Returns:
        `<this package>/urdf/<product>_description` for 'urdf' (the ROS package
        of that name: package.xml, the .urdf files, meshes/, config/, launch/),
        `<this package>/mujoco/<product>` for 'mujoco' (the scene and model
        .xml files, assets/). The same folder a release ZIP unpacks to.

    Raises:
        ValueError: an unknown product or format; the message lists the valid ones.
    """
    if product not in PRODUCTS:
        raise ValueError(f'unknown product {product!r}: one of {", ".join(PRODUCTS)}')
    if model_format not in FORMATS:
        raise ValueError(f'unknown format {model_format!r}: one of {", ".join(FORMATS)}')
    if model_format == 'urdf':
        return _ROOT / 'urdf' / f'{product}_description'
    return _ROOT / 'mujoco' / product


def package_info(product: str, model_format: str = 'urdf') -> dict:
    """What a model package says about itself: its `sim2bot.robot.json`, parsed.

    Args:
        product: one of PRODUCTS.
        model_format: 'urdf' (the default) or 'mujoco'.

    Returns:
        A dict. The keys every package has: 'name', 'category' ('arm' or
        'gripper'), 'packageVersion' (equal to `__version__`), 'license',
        'entry' (the default model file, relative to the package folder) and
        'variants' (a list of dicts, each with an 'id', a 'label' and its own
        'entry'). Other keys depend on the product.

    Raises:
        ValueError: an unknown product or format.
    """
    path = package_dir(product, model_format) / 'sim2bot.robot.json'
    return json.loads(path.read_text(encoding='utf-8'))


def variants(product: str, model_format: str = 'urdf') -> list:
    """The ids of a package's variants, in the package's own order.

    An arm's variants are its end-effector configurations ('par6' and
    'parol6': 'flange', 'msg', 'msg-tpu-glue', 'ssg48', 'ssg48-stock',
    'pneumatic'); a standalone gripper's are its jaw options ('msg': 'solid',
    'soft-tpu'; 'ssg48': 'solid', 'fin-ray'); 'raft' has one, 'leader'. A
    product has the same ids in both formats.

    Args:
        product: one of PRODUCTS.
        model_format: 'urdf' (the default) or 'mujoco'.

    Returns:
        A list of str, to pass to `model_file`.

    Raises:
        ValueError: an unknown product or format.
    """
    return [item['id'] for item in package_info(product, model_format)['variants']]


def model_file(product: str, variant: str | None = None, model_format: str = 'urdf') -> Path:
    """The model file to open for one variant of a product.

    Args:
        product: one of PRODUCTS.
        variant: an id from `variants(product, model_format)`; None (the
            default) = the package's default model.
        model_format: 'urdf' (the default) or 'mujoco'.

    Returns:
        The path of a .urdf file ('urdf') or of a MuJoCo .xml file ('mujoco')
        inside the package folder.

    Raises:
        ValueError: an unknown product, format or variant; the message lists
            the valid ones.
    """
    info = package_info(product, model_format)
    folder = package_dir(product, model_format)
    if variant is None:
        return folder / info['entry']
    for item in info['variants']:
        if item['id'] == variant:
            return folder / item['entry']
    known = ', '.join(item['id'] for item in info['variants'])
    raise ValueError(f'unknown variant {variant!r} of {product} ({model_format}): one of {known}')
