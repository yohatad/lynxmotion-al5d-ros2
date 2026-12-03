"""The tests need CoraPlex (the cognitive_robot_abstract_machine monorepo) in this Python."""

import importlib.util

import pytest

#: CoraPlex 26.10 or newer (``cramph`` came with it)
_HAS_CORAPLEX = all(importlib.util.find_spec(name) is not None
                    for name in ('coraplex', 'semantic_digital_twin', 'cramph'))

collect_ignore_glob = [] if _HAS_CORAPLEX else ['test_*.py']


@pytest.hookimpl(tryfirst=True)
def pytest_ignore_collect(collection_path):
    """Leave out every test when CoraPlex is not installed.

    ``collect_ignore_glob`` is not enough when ROS 2 is sourced: the launch_testing pytest
    plugin answers this hook with False for every file, which ends the hook before pytest reads
    the ignore list.
    """
    if not _HAS_CORAPLEX and collection_path.name.startswith('test_'):
        return True
    return None


def pytest_report_header(config):
    if not _HAS_CORAPLEX:
        return 'pr2_pick_place_exercises: CoraPlex NOT found, tests are not collected'
    return 'pr2_pick_place_exercises: CoraPlex found'
