"""The settings file really is the single source: change a value in a copy
of camera_perception.yaml and every consumer sees it (no ROS needed).

Run:  python3 -m pytest test/test_settings.py -q
"""
import json
import os
import subprocess
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, '..')
CONFIG = os.path.join(PKG, 'config', 'camera_perception.yaml')

# runs in a fresh Python so the edited file is what gets imported
PROBE = r'''
import json, sys
sys.path.insert(0, sys.argv[1])
from fastener_detector import settings
from fastener_detector.classifier import ClassifierParams, CLASS_COLOURS
from fastener_detector.aruco import ArucoParams, AUTO_ORDER
from fastener_detector.workspace_guard import GuardParams, ARM_COLOUR
print(json.dumps({
    'diff_thresh': ClassifierParams().diff_thresh,
    'min_area': ClassifierParams().min_area,
    'dictionary': ArucoParams().dictionary,
    'auto_order': AUTO_ORDER,
    'skin_cr_min': GuardParams().skin_cr_min,
    'zone_ids': GuardParams().zone_marker_ids,
    'washer_colour': list(CLASS_COLOURS['washer']),
    'arm_colour': list(ARM_COLOUR),
    'det': settings.node_params('fastener_detector'),
    'vs': settings.node_params('video_source'),
    'guard': settings.node_params('workspace_guard'),
}))
'''


def _probe(config_path):
    env = dict(os.environ, CAMERA_PERCEPTION_CONFIG=config_path)
    out = subprocess.run([sys.executable, '-c', PROBE, PKG], env=env,
                         capture_output=True, text=True, check=True)
    return json.loads(out.stdout)


def _edited(tmp_path, edit):
    with open(CONFIG) as f:
        cfg = yaml.safe_load(f)
    edit(cfg)
    p = tmp_path / 'edited.yaml'
    p.write_text(yaml.safe_dump(cfg))
    return str(p)


def test_one_edit_reaches_everything(tmp_path):
    def edit(c):
        c['camera']['width'] = 1280
        c['camera']['camera_fps'] = 30          # int: must become float
        c['aruco']['dictionary'] = 'DICT_4X4_50'
        c['aruco']['auto_order'] = ['DICT_4X4_50']
        c['classifier']['diff_thresh'] = 25
        c['classifier']['min_area'] = 700       # int: must become float
        c['workspace_guard']['skin_cr_min'] = 140
        c['workspace_guard']['zone_marker_ids'] = [0, 1, 2, 3]
        c['colours']['washer'] = [1, 2, 3]
        c['colours']['arm'] = [4, 5, 6]
    r = _probe(_edited(tmp_path, edit))

    assert r['diff_thresh'] == 25 and r['det']['diff_thresh'] == 25
    assert r['min_area'] == 700.0 and isinstance(r['det']['min_area'], float)
    assert r['dictionary'] == 'DICT_4X4_50'
    assert r['det']['aruco_dictionary'] == 'DICT_4X4_50'
    assert r['guard']['aruco_dictionary'] == 'DICT_4X4_50'
    assert r['auto_order'] == ['DICT_4X4_50']
    # shared camera section reaches all three nodes
    for node in ('det', 'vs', 'guard'):
        assert r[node]['width'] == 1280
        assert r[node]['camera_fps'] == 30.0
        assert isinstance(r[node]['camera_fps'], float)
    assert r['skin_cr_min'] == 140 and r['guard']['skin_cr_min'] == 140
    assert r['zone_ids'] == [0, 1, 2, 3]
    assert r['guard']['zone_marker_ids'] == '0 1 2 3'   # ROS string form
    assert r['washer_colour'] == [1, 2, 3]
    assert r['arm_colour'] == [4, 5, 6]


def test_node_section_overrides_shared_camera(tmp_path):
    def edit(c):
        c['camera']['width'] = 800
        c['workspace_guard']['width'] = 320
    r = _probe(_edited(tmp_path, edit))
    assert r['det']['width'] == 800 and r['vs']['width'] == 800
    assert r['guard']['width'] == 320


def test_missing_value_is_a_clear_error(tmp_path):
    p = _edited(tmp_path, lambda c: c['classifier'].pop('diff_thresh'))
    env = dict(os.environ, CAMERA_PERCEPTION_CONFIG=p)
    out = subprocess.run([sys.executable, '-c', PROBE, PKG], env=env,
                         capture_output=True, text=True)
    assert out.returncode != 0
    assert 'diff_thresh' in out.stderr and 'classifier' in out.stderr


def test_every_key_in_the_file_is_used():
    """Catches typos and dead settings: each key must be declared by a node
    (or be a dataclass field / gui / colour setting)."""
    import dataclasses
    sys.path.insert(0, PKG)
    from fastener_detector import settings
    from fastener_detector.classifier import ClassifierParams
    from fastener_detector.workspace_guard import GuardParams

    def src(*names):
        return ''.join(open(os.path.join(PKG, 'fastener_detector', n)).read()
                       for n in names)
    readers = {
        'fastener_detector': (src('detector_node.py', 'gui_node.py'),
                              ClassifierParams),
        # image_topic is used by the launch file, as a remap
        'video_source': (src('video_source_node.py') + open(os.path.join(
            PKG, 'launch', 'fastener_detector.launch.py')).read(), None),
        'workspace_guard': (src('workspace_guard_node.py'), GuardParams),
    }
    unused = []
    for node, (code, dc) in readers.items():
        fields = {f.name for f in dataclasses.fields(dc)} if dc else set()
        for key in settings.node_params(node):
            if key not in fields and key not in settings.ARUCO_ROS_NAMES \
                    and f"'{key}'" not in code:
                unused.append(f'{node} never declares {key}')
    with open(CONFIG) as f:
        cfg = yaml.safe_load(f)
    aruco_fields = set(settings.ARUCO_ROS_NAMES.values()) | {'auto_order'}
    unused += [f'aruco.{k}' for k in cfg['aruco'] if k not in aruco_fields]
    gui_code = src('gui_node.py', 'video_shrink.py')
    unused += [f'gui.{k}' for k in cfg['gui'] if f"'{k}'" not in gui_code]
    for name in cfg['colours']:
        settings.colour(name)               # all valid B, G, R
    assert not unused, unused
