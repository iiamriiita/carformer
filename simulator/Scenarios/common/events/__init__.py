"""
common.events — Event handler package.

Importing this package populates the HANDLERS registry by side-effect:
each submodule registers its handler class(es) via the @register
decorator on import.

The runner does `from common.events import get_handler` and then
`get_handler("manual_drive")` etc. to look up handler classes by the
`handler:` field in event YAMLs.

Layout:
  base.py                 — EventHandler base class + registry + helpers
  manual_drive.py         — shared across all quadrants
  custom_scenarios.py     — CUSTOM_BLOCKED / NEAR_MISS / DETOUR handlers
  nvla/                   — timed-drive base class the custom handlers inherit from
    nvla_drive.py
"""

# Re-export the public surface so callers can `from common.events
# import get_handler, EventHandler` without reaching into base.py.
from .base import (  # noqa: F401
    EventHandler, LapDetector, ParkingFlow,
    HANDLERS, register, get_handler,
)

# Importing each submodule below runs its module-level @register(...)
# decorators, which populate HANDLERS. The runner only needs to import
# `common.events`; it doesn't need to know the module paths.
from . import manual_drive  # noqa: F401
from . import nvla          # noqa: F401
from . import custom_scenarios 