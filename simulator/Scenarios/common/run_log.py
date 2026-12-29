"""
run_log.py — copy the runner's stdout/stderr into <session_dir>/runner.log.

LINE BUFFERED on purpose: run_segment.py ends in os._exit(0), which flushes
nothing, so anything still in a block buffer at that moment would be lost.

This is a Python-level tee: output that native libraries write straight to fd 1
is not captured. record_scenario.py reads the whole process output instead.
"""

import os
import sys


class _Tee:
    """Writes to the original stream and a log file. Never raises: a logging
    failure must not be able to kill a study run."""

    def __init__(self, stream, fh):
        self._stream = stream
        self._fh = fh

    def write(self, data):
        try:
            self._stream.write(data)
        except Exception:
            pass
        try:
            self._fh.write(data)
        except Exception:
            pass
        return len(data)

    def flush(self):
        for target in (self._stream, self._fh):
            try:
                target.flush()
            except Exception:
                pass

    def isatty(self):
        try:
            return self._stream.isatty()
        except Exception:
            return False

    def fileno(self):
        # Some libraries probe this; hand back the real stream's descriptor
        # so they keep working (their writes then bypass the tee — see the
        # module docstring).
        return self._stream.fileno()


def install_tee(path):
    """Point sys.stdout/sys.stderr at `path` as well as the terminal.

    Truncates the file (one session per file, matching how the shell
    terminals are teed). Returns the open handle, or None if anything went
    wrong — callers should not care either way.
    """
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        fh = open(path, "w", buffering=1, encoding="utf-8", errors="replace")
        sys.stdout = _Tee(sys.__stdout__, fh)
        sys.stderr = _Tee(sys.__stderr__, fh)
        return fh
    except Exception as e:
        print(f"[run_log] could not open {path} ({e}); continuing without a "
              f"log file")
        return None
