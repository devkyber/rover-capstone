"""Add a JUnit destination while executing the linked runner unchanged.

The runner supplies its own pytest arguments, plugin and completeness checks.
Only append the reporting option; preserve its collection and exit status.
"""
from pathlib import Path
import runpy
import sys

import pytest


script, result = (Path(value).resolve() for value in sys.argv[1:])
pytest_main = pytest.main


def reported_main(args, plugins=None):
    return pytest_main([*args, '--junitxml=' + str(result)], plugins=plugins)


pytest.main = reported_main
runpy.run_path(str(script), run_name='__main__')
