import signal
import threading
from concurrent.futures import ThreadPoolExecutor

import pytest

from rover_drive.run_manifest import closing_recording


def test_shutdown_preserves_sigterm_and_restores_sigint_on_error():
    before = signal.getsignal(signal.SIGINT)
    term = signal.getsignal(signal.SIGTERM)
    with pytest.raises(OSError):
        with closing_recording():
            assert signal.getsignal(signal.SIGINT) == signal.SIG_IGN
            assert signal.getsignal(signal.SIGTERM) == term
            raise OSError("write failed")
    assert signal.getsignal(signal.SIGINT) == before


def test_worker_shutdown_leaves_handlers_untouched():
    before = signal.getsignal(signal.SIGINT)

    def close():
        assert threading.current_thread() is not threading.main_thread()
        with closing_recording():
            return signal.getsignal(signal.SIGINT)

    with ThreadPoolExecutor(1) as pool:
        assert pool.submit(close).result(timeout=3) == before
