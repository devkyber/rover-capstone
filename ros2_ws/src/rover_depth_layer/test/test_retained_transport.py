"""Surface native transport crashes when gtest cannot finish its XML report."""
import os
from pathlib import Path
import subprocess
from xml.etree import ElementTree

import pytest


def test_retained_transport_completed_without_native_error():
    configured = os.environ.get('RETAINED_LAYER_TEST_EXECUTABLE')
    if not configured:
        pytest.skip('CMake supplies the Humble transport executable')
    executable = Path(configured)
    report = executable.parent/'test_results/rover_depth_layer/test_retained_layer.gtest.xml'
    if report.exists():
        result = ElementTree.parse(report).getroot()
        if int(result.get('tests', 0)) >= 3 and not any(
                int(result.get(key, 0)) for key in ('errors', 'failures')):
            return
    # Only retry a native failure or missing report, retaining all its output
    # in pytest XML so the queue's assertion summaries include the cause.
    result = subprocess.run([str(executable)], stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, timeout=60)
    assert result.returncode == 0, f'native return code {result.returncode}:\n{result.stdout}'
