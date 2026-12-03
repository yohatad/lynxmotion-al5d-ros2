"""Test configuration: the CoraPlex tests are only collected when CoraPlex is installed."""

import importlib.util

import pytest

#: Test files that need CoraPlex 26.10 or newer (``cramph`` came with it)
CORAPLEX_TESTS = ('test_actions.py',)

_HAS_CORAPLEX = all(importlib.util.find_spec(name) is not None
                    for name in ('coraplex', 'semantic_digital_twin', 'cramph'))

collect_ignore = [] if _HAS_CORAPLEX else list(CORAPLEX_TESTS)


@pytest.hookimpl(tryfirst=True)
def pytest_ignore_collect(collection_path):
    """Leave out the CoraPlex tests when CoraPlex is not installed.

    ``collect_ignore`` above is not enough when ROS 2 is sourced: the launch_testing pytest
    plugin answers this hook with False for every file, which ends the hook before pytest reads
    ``collect_ignore``.
    """
    if not _HAS_CORAPLEX and collection_path.name in CORAPLEX_TESTS:
        return True
    return None


def pytest_report_header(config):
    """Say whether the CoraPlex tests are part of this run."""
    if _HAS_CORAPLEX:
        return 'module11: CoraPlex found, action tests enabled'
    return 'module11: CoraPlex NOT found, action tests (test_actions.py) are not collected'
