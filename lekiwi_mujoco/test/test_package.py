"""Package boundaries and explicit data paths without ROS discovery."""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

pytest.importorskip('mujoco')
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lekiwi_mujoco import build_mujoco_models as builder  # noqa: E402, I100


def test_explicit_paths_do_not_require_package_discovery(monkeypatch, tmp_path):
    def unavailable(name):
        raise AssertionError(f'Unexpected package lookup: {name}')

    monkeypatch.setattr(builder, 'package_share', unavailable)
    result = builder.build(
        tmp_path / 'model.xml',
        absolute=True,
        control_dir=ROOT.parent / 'lekiwi_control',
        description_dir=ROOT.parent / 'lekiwi_description',
        hardware_config=ROOT.parent / 'lekiwi_bringup/config/hardware.yaml',
    )
    assert result.is_file()


def test_dependencies_do_not_point_back_to_control():
    for root in (ROOT, ROOT.parent / 'lekiwi_description'):
        package = ET.parse(root / 'package.xml').getroot()
        assert 'lekiwi_control' not in [entry.text for entry in package if 'depend' in entry.tag]
    assert ET.parse(ROOT / 'package.xml').findtext('export/build_type') == 'ament_python'


def test_the_simulations_plugin_config_only_names_plugins_the_estop_module_registers():
    import xml.etree.ElementTree as ET

    import yaml

    plugins = yaml.safe_load((ROOT / 'config/mujoco_ros2_control_plugins.yaml').read_text())[
        '/**'
    ]['ros__parameters']['mujoco_plugins']
    ours = {p['type'] for p in plugins.values() if p['type'].startswith('mujoco_ros2_plugins/')}
    registered = {
        c.get('name')
        for c in ET.parse(ROOT.parent / 'modules/mujoco_ros2_plugins/plugins.xml')
        .getroot()
        .iter('class')
    }
    assert ours == {'mujoco_ros2_plugins/EmergencyStopPlugin'} and ours <= registered
    assert 'mujoco_ros2_plugins' in [
        e.text for e in ET.parse(ROOT / 'package.xml').getroot() if 'depend' in e.tag
    ]
