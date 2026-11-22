"""Loads config/camera_perception.yaml - the one settings file for the whole
package - and hands its values to everything else.

Nothing else in the package holds a default value: the dataclasses
(ClassifierParams, ArucoParams, GuardParams), every node's ROS parameters,
the launch files and the colours all come from here.

Which file is read (first one found):
  1. $CAMERA_PERCEPTION_CONFIG
  2. <package source>/config/camera_perception.yaml   (tests, symlink installs)
  3. <ament share>/fastener_detector/config/camera_perception.yaml

No ROS imports at module level, so the classifier / guard can still be used
and tested without ROS.
"""
from __future__ import annotations

import copy
import dataclasses
import os
import typing
from functools import lru_cache
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml

PACKAGE = 'fastener_detector'
FILE_NAME = 'camera_perception.yaml'
ENV_VAR = 'CAMERA_PERCEPTION_CONFIG'

# ROS parameter name -> ArucoParams field. One table, used by every node.
ARUCO_ROS_NAMES = {
    'aruco_enabled': 'enabled',
    'aruco_dictionary': 'dictionary',
    'aruco_marker_length_m': 'marker_length_m',
    'camera_fx': 'fx', 'camera_fy': 'fy',
    'camera_cx': 'cx', 'camera_cy': 'cy',
    'aruco_mask_margin': 'mask_margin',
}

# Types of the plain (non-dataclass) node settings, so `15` and `15.0` both
# work in the YAML and ROS always sees the same type (a ROS parameter can't
# change type later, e.g. with `ros2 param set ... camera_fps 12.5`).
_FLOAT_KEYS = {'camera_fps', 'fallback_fps', 'yolo_conf', 'fps',
               'publish_rate', 'stale_timeout_s', 'status_period_s',
               'camera_retry_s', 'stale_grab_s'}
_INT_KEYS = {'width', 'height', 'max_width', 'detect_every', 'smooth_checks',
             'jpeg_quality', 'max_stale_run'}


class ConfigError(RuntimeError):
    pass


# ---------------------------------------------------------------------- #
# finding / reading the file
# ---------------------------------------------------------------------- #
def _candidates() -> List[Path]:
    out = []
    env = os.environ.get(ENV_VAR)
    if env:
        out.append(Path(os.path.expanduser(env)))
    # resolve(): with colcon --symlink-install this leads back to src/
    out.append(Path(__file__).resolve().parent.parent / 'config' / FILE_NAME)
    try:
        from ament_index_python.packages import get_package_share_directory
        out.append(Path(get_package_share_directory(PACKAGE)) / 'config'
                   / FILE_NAME)
    except Exception:                                    # noqa: BLE001
        pass                    # no ROS, or package not installed
    return out


@lru_cache(maxsize=1)
def config_path() -> Path:
    cands = _candidates()
    if os.environ.get(ENV_VAR) and not cands[0].is_file():
        raise ConfigError(f'{ENV_VAR}={cands[0]} does not exist')
    for p in cands:
        if p.is_file():
            return p
    raise ConfigError('could not find ' + FILE_NAME + '; looked in:\n  ' +
                      '\n  '.join(str(p) for p in cands))


@lru_cache(maxsize=1)
def _raw() -> Dict[str, Any]:
    path = config_path()
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except yaml.YAMLError as e:
        raise ConfigError(f'{path} is not valid YAML:\n{e}') from e
    if not isinstance(data, dict):
        raise ConfigError(f'{path}: expected sections like "camera:" at the '
                          'top level')
    return data


def reload():
    """Forget the cached file (e.g. after editing it in a running Python)."""
    config_path.cache_clear()
    _raw.cache_clear()


def section(name: str) -> Dict[str, Any]:
    """A copy of one top-level section of the file."""
    data = _raw()
    if name not in data or not isinstance(data[name], dict):
        raise ConfigError(f'{config_path()}: missing section "{name}:"')
    return copy.deepcopy(data[name])


def get(section_name: str, key: str):
    s = section(section_name)
    if key not in s:
        raise ConfigError(f'{config_path()}: missing "{key}" in section '
                          f'"{section_name}:"')
    return s[key]


# ---------------------------------------------------------------------- #
# type conversion
# ---------------------------------------------------------------------- #
def to_bool(v) -> bool:
    if isinstance(v, str):
        s = v.strip().lower()
        if s in ('true', 'yes', 'on', '1'):
            return True
        if s in ('false', 'no', 'off', '0', ''):
            return False
        raise ValueError(f'not a true/false value: {v!r}')
    return bool(v)


def ids_to_list(v) -> List[int]:
    """'0 1 2 3', '0,1,2,3', [0, 1, 2, 3] or '' -> list of ints."""
    if v is None:
        return []
    if isinstance(v, (list, tuple)):
        return [int(x) for x in v]
    if isinstance(v, int):
        return [v]
    return [int(t) for t in str(v).replace(',', ' ').split()]


def ids_to_str(v) -> str:
    return ' '.join(str(i) for i in ids_to_list(v))


def _cast(value, typ, where: str):
    try:
        if typ is bool:
            return to_bool(value)
        if typ is int:
            if isinstance(value, float) and not value.is_integer():
                raise ValueError('needs a whole number')
            return int(value)
        if typ is float:
            return float(value)
        if typ is str:
            return '' if value is None else str(value)
        if typing.get_origin(typ) in (list, List):
            return ids_to_list(value)
    except (TypeError, ValueError) as e:
        raise ConfigError(f'{config_path()}: {where} = {value!r}: {e}') \
            from e
    return value


def _plain_type(key: str, value):
    if key in _FLOAT_KEYS:
        return float
    if key in _INT_KEYS:
        return int
    return type(value) if value is not None else str


# ---------------------------------------------------------------------- #
# dataclass defaults
# ---------------------------------------------------------------------- #
def defaults_from(section_name: str):
    """Class decorator, put UNDER @dataclass: every annotated field takes its
    default from that section of the YAML (converted to the field's type).

        @dataclass
        @settings.defaults_from('classifier')
        class ClassifierParams:
            diff_thresh: int
    """
    def deco(cls):
        values = section(section_name)
        hints = typing.get_type_hints(cls)
        missing = [n for n in cls.__dict__.get('__annotations__', {})
                   if n not in values]
        if missing:
            raise ConfigError(
                f'{config_path()}: section "{section_name}:" is missing '
                + ', '.join(missing))
        for name in cls.__dict__.get('__annotations__', {}):
            typ = hints[name]
            v = _cast(values[name], typ, f'{section_name}.{name}')
            if isinstance(v, (list, dict)):
                setattr(cls, name, dataclasses.field(
                    default_factory=lambda v=v: copy.deepcopy(v)))
            else:
                setattr(cls, name, v)
        return cls
    return deco


# ---------------------------------------------------------------------- #
# per-node ROS parameter defaults
# ---------------------------------------------------------------------- #
def _typed(d: Dict[str, Any], where: str) -> Dict[str, Any]:
    return {k: _cast(v, _plain_type(k, v), f'{where}.{k}')
            for k, v in d.items()}


def aruco_ros_params() -> Dict[str, Any]:
    """The aruco section under its ROS parameter names."""
    from .aruco import ArucoParams          # typed by the dataclass
    ap = dataclasses.asdict(ArucoParams())
    return {ros: ap[field] for ros, field in ARUCO_ROS_NAMES.items()}


def node_params(node: str) -> Dict[str, Any]:
    """Default ROS parameters for a node, already typed:
    camera section, then aruco (detector / guard), then the node's own
    section (which wins). 'fastener_detector' also gets every classifier
    field; 'workspace_guard' every GuardParams field."""
    out = _typed(section('camera'), 'camera')
    if node == 'fastener_detector':
        out.update(aruco_ros_params())
        out.update(_typed(section('fastener_detector'), 'fastener_detector'))
        from .classifier import ClassifierParams
        out.update(dataclasses.asdict(ClassifierParams()))
    elif node == 'video_source':
        out['source'] = _cast(get('fastener_detector', 'source'), str,
                              'fastener_detector.source')
        out.update(_typed(section('video_source'), 'video_source'))
    elif node == 'workspace_guard':
        out['aruco_dictionary'] = aruco_ros_params()['aruco_dictionary']
        own = section('workspace_guard')
        from .workspace_guard import GuardParams
        gp = dataclasses.asdict(GuardParams())
        gp['zone_marker_ids'] = ids_to_str(gp['zone_marker_ids'])
        out.update(_typed({k: v for k, v in own.items() if k not in gp},
                          'workspace_guard'))
        out.update(gp)
    else:
        raise ConfigError(f'unknown node "{node}"')
    return out


def colour(name: str):
    c = get('colours', name)
    try:
        b, g, r = (int(x) for x in c)
    except (TypeError, ValueError) as e:
        raise ConfigError(f'{config_path()}: colours.{name} should be '
                          f'[B, G, R], got {c!r}') from e
    return (b, g, r)


def cast_like(default, text: str):
    """Convert a launch-file string to the type of a config default."""
    return _cast(text, type(default), 'launch argument')


def summary() -> str:
    """One line for the log: which file the node is using."""
    return f'settings from {config_path()}'


if __name__ == '__main__':          # python3 -m fastener_detector.settings
    print(summary())
    for _n in ('fastener_detector', 'video_source', 'workspace_guard'):
        print(f'\n[{_n}]')
        for _k, _v in node_params(_n).items():
            print(f'  {_k}: {_v!r}')
