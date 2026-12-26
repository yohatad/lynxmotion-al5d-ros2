"""The launch file loads and declares its arguments."""

import importlib.util
import pathlib

LAUNCH = pathlib.Path(__file__).resolve().parents[1] / 'launch' / 'real_sliders.launch.py'


def test_real_sliders_launch_file_builds():
    spec = importlib.util.spec_from_file_location('real_sliders_launch', LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    description = module.generate_launch_description()
    arguments = {a.name: a.default_value for a in description.get_launch_arguments()}
    assert set(arguments) == {'config', 'port', 'speed', 'sliders'}
    assert arguments['port'][0].text == '/dev/ttyUSB0'
    assert arguments['config'][0].text == 'robot_3_config.txt'
