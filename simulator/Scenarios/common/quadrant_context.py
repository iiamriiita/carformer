"""
quadrant_context.py — QuadrantContext base class + factory registry.

A QuadrantContext is the home for QUADRANT-SCOPE state: services that must
outlive any single event handler and stay alive across the whole
`run_segment.py <quadrant>` session (see Scenarios/integration_recon.md §4.1).
The runner owns exactly one context per session and drives its lifecycle;
handlers receive it as `self.context` (may be the no-op default) and may
read/call it, but never construct or tear it down.

The two-pattern rule — which mechanism carries cross-event state:

  1. BOUNDARY-SIZED FACTS (scores, counters, final states) flow through
     teardown() summary dicts into session_summary.json, which the runner
     writes incrementally after every event. That is the established PVHA
     pattern (e.g. the victory lap reads prior events' scores back from the
     JSON at handler init). If a value only matters AT event boundaries,
     use this — not a context.

  2. LIVING SERVICES — objects that are ticked or drawn EVERY FRAME and/or
     own CARLA actors spanning segments (a quadrant countdown timer, a
     weather controller whose ramp origin must survive handoffs, ambient
     traffic, a shared route-arc tracker) — live in a QuadrantContext.

When NOT to use a context: per-event state (instance attributes on the
handler), anything derivable from config/route files at handler init, or
one-shot boundary values (pattern 1). A quadrant with no such services
simply doesn't name one — the runner then uses this base class directly,
and every hook is a safe no-op.

Discovery mirrors the event-handler registry (common/events/base.py):
a quadrant package registers a factory with @register_context("name") at
import time, and the quadrant's config.yaml opts in with `context: <name>`.
Quadrant-specific context CONTENTS belong in that quadrant's territory
(e.g. common/events/<quadrant>/); only this generic mechanism is shared.

Runner-driven lifecycle (wired in run_segment.py):

    ctx = <factory>()                 # resolved from config, pre-CARLA
    ctx.setup(world, vehicle, client, config, session_dir)   # after ego +
                                                             # camera exist
    per event:
        ctx.on_event_start(event_id)      # before handler construction
        per frame:
            ctx.pre_frame(sim_time_s, dt_s)   # before handler.per_frame
            ...handler.per_frame...
            ctx.draw(display)                 # after per_frame, pre-flip —
                                              # quadrant widgets render on
                                              # top of handler output
        ctx.on_event_end(event_id, summary)   # after teardown summary
    ctx.teardown()                    # runner finally, before actor cleanup
"""


# ===== Context factory registry ===========================================

CONTEXTS = {}   # name -> QuadrantContext factory (class or callable)


def register_context(name):
    """Decorator: registers a context factory under `name` in CONTEXTS."""
    def decorator(cls):
        if name in CONTEXTS:
            raise ValueError(
                f"Duplicate context registration for {name!r}: "
                f"existing={CONTEXTS[name]!r}, new={cls!r}"
            )
        CONTEXTS[name] = cls
        return cls
    return decorator


def get_context(name):
    """Look up a registered context factory by name. Raises KeyError with
    a list of known factories if not found."""
    if name not in CONTEXTS:
        raise KeyError(
            f"Unknown quadrant context: {name!r}. "
            f"Known contexts: {sorted(CONTEXTS)}"
        )
    return CONTEXTS[name]


# ===== QuadrantContext base class =========================================

class QuadrantContext:
    """Default quadrant context: every lifecycle hook is a safe no-op, so
    quadrants that declare no `context:` in config.yaml run byte-identically
    to the pre-context runner. Subclasses override only what they need."""

    def setup(self, world, vehicle, client, config, session_dir):
        """Called once, after the ego is spawned and the camera is attached.
        Acquire quadrant-scope services / CARLA actors here."""
        pass

    # The handler currently running, set by run_segment.py at each event
    # start (None before the first event). Read-only for contexts.
    active_handler = None

    def pre_frame(self, sim_time_s, dt_s):
        """Called every frame BEFORE handler.per_frame. Tick living
        services (timers, ambient traffic, arc trackers) here."""
        pass

    def draw(self, display):
        """Called every frame AFTER handler.per_frame and before
        pygame.display.flip(). Quadrant-scope widgets drawn here always
        render on top of the handler's output."""
        pass

    def on_event_start(self, event_id):
        """Called when the runner is about to construct the event's
        handler (prewarmed or cold)."""
        pass

    def on_event_end(self, event_id, summary):
        """Called after the event's teardown(); `summary` is the dict the
        runner records in session_summary.json."""
        pass

    def teardown(self):
        """Called once in the runner's finally, BEFORE actor/camera
        cleanup. Must be bulletproof — release anything setup() acquired."""
        pass


# ===== Public surface =====================================================

__all__ = [
    "CONTEXTS", "register_context", "get_context",
    "QuadrantContext",
]
