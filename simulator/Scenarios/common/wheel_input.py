"""
wheel_input.py — Direct Pygame steering-wheel input (Logitech G29, SensoDrive).

Call WheelInput.start() once before the event loop, then WheelInput.apply(control)
each frame to overwrite steer/throttle/brake/reverse from the wheel.

Keyboard/wheel arbitration: the wheel only has authority while it is actively
being USED (turned past a small threshold, in motion, or a pedal pressed — held
briefly so authority doesn't flicker). While idle apply() is a no-op and
is_active() is False, so keyboard steering works normally.
"""

import os
import sys
import time

import pygame

# ---- Wheel-activity arbitration (keyboard/wheel coexistence). ------------
# The wheel counts as ACTIVE only while it is being used: |steer| above
# STEER_ACTIVE, steer moving between frames, or a pedal pressed. Activity is
# held for ACTIVE_HOLD_S so authority doesn't flicker at center crossings.
STEER_ACTIVE   = 0.03
STEER_MOVE_EPS = 0.005
STEER_DEADZONE = 0.02
STEER_SCALE    = 1.0
PEDAL_ACTIVE   = 0.05
PEDAL_NOISE_DEADZONE = 0.02
ACTIVE_HOLD_S  = 0.5


class WheelInput:
    """
    Public API — used by run_segment.py.

    Usage:
        wheel = WheelInput()
        wheel.start()                  # once, before event loop
        ...
        wheel.apply(control)           # each frame, before per_frame()
        handler.per_frame(..., wheel_active=wheel.is_active())
        vehicle.apply_control(control) # once, after both inputs merged
        ...
        wheel.stop()                   # in finally block
    """

    def __init__(self, enabled=True):
        if not pygame.joystick.get_init():
            pygame.joystick.init()
        pygame.joystick.init()
        direct_count = pygame.joystick.get_count()
        self._direct = None
        self._direct_sensodrive = False
        self._ffb = None
        self._ffb_device = None
        self._enabled = enabled and direct_count > 0
        # Activity-arbitration state (see module constants above).
        self._last_steer   = None
        self._filtered_steer = 0.0
        self._active_until = 0.0
        self._last_reverse_toggle_pressed = False
        try:
            self._steer_offset = float(os.environ.get("TEAMCARFORMERS_STEER_OFFSET", "0.0"))
        except (TypeError, ValueError):
            self._steer_offset = 0.0
        try:
            self._steer_scale = float(os.environ.get("TEAMCARFORMERS_STEER_SCALE", str(STEER_SCALE)))
            self._steer_scale = max(0.1, min(2.0, self._steer_scale))
        except (TypeError, ValueError):
            self._steer_scale = STEER_SCALE
        if enabled and direct_count == 0:
            print('[wheel_input] no joystick found — wheel input disabled (keyboard only)')

    def start(self):
        if not self._enabled:
            return

        try:
            pygame.joystick.init()
            if pygame.joystick.get_count() == 0:
                self._enabled = False
                return
            self._direct = pygame.joystick.Joystick(0)
            self._direct.init()
            self._configure_direct_joystick(self._direct)
        except Exception as e:
            print(f'[wheel_input] failed to start direct joystick: {e}')
            self._enabled = False

    def _configure_direct_joystick(self, joystick):
        self._direct = joystick
        self._direct_sensodrive = (
            self._direct.get_name() == "SensoDrive Virtual Wheel"
        )
        is_g29 = self._direct.get_name() == "Logitech G29 Driving Force Racing Wheel"
        if is_g29:
            self._steer_offset = 0.0
            print('[wheel_input] Logitech G29 steering center: kernel-normalized 0.000')
        elif os.environ.get("TEAMCARFORMERS_STEER_CALIBRATE", "").lower() in (
                "1", "true", "yes", "on"):
            pygame.event.pump()
            samples = [float(self._direct.get_axis(0)) for _ in range(20)]
            self._steer_offset = sum(samples) / len(samples)
            print(f'[wheel_input] steering center calibrated at {self._steer_offset:+.3f}')
        elif os.environ.get("TEAMCARFORMERS_STEER_OFFSET") is None:
            pygame.event.pump()
            samples = [float(self._direct.get_axis(0)) for _ in range(20)]
            center = sum(samples) / len(samples)
            if abs(center) > 0.001:
                self._steer_offset = center
                print(f'[wheel_input] steering center calibrated at {self._steer_offset:+.3f}')
        elif self._steer_offset != 0.0:
            print(f'[wheel_input] steering center offset {self._steer_offset:+.3f}')
        if is_g29:
            self._steer_scale = 1.0
            self._configure_g29_force_feedback()
            print('[wheel_input] Logitech G29 steering range: 900 deg total (0 deg at startup center)')

        profile = " (SensoDrive axes)" if self._direct_sensodrive else ""
        print(f'[wheel_input] direct Pygame joystick{profile}: '
              f'{self._direct.get_name()}')

    def _configure_g29_force_feedback(self):
        """Set a light G29 self-centering spring to 10% strength."""
        try:
            import glob
            import evdev

            candidates = glob.glob("/dev/input/by-id/*G29*event-joystick")
            if not candidates:
                candidates = glob.glob("/dev/input/event*")

            for path in candidates:
                try:
                    device = evdev.InputDevice(path)
                    if "G29" not in device.name:
                        continue
                    device.write(evdev.ecodes.EV_FF,
                                 evdev.ecodes.FF_AUTOCENTER,
                                 13107)
                    self._ffb_device = device
                    print('[wheel_input] Logitech G29 force feedback: 20% auto-center')
                    return
                except (OSError, PermissionError, evdev.UInputError):
                    continue
        except ImportError:
            pass

        try:
            if hasattr(self._direct, "rumble"):
                self._direct.rumble(0.1, 0.1, 250)
                print('[wheel_input] Logitech G29 force feedback: Pygame 20% rumble fallback')
        except Exception:
            pass

    def _direct_snapshot(self):
        if self._direct is None:
            return None
        steer = float(self._direct.get_axis(0)) - self._steer_offset
        steer = max(-1.0, min(1.0, steer * self._steer_scale))
        if self._direct_sensodrive:
            throttle = (float(self._direct.get_axis(1)) + 1.0) / 2.0
            brake = (float(self._direct.get_axis(2)) + 1.0) / 2.0
            reverse_toggle = float(self._direct.get_axis(3)) >= 0.5
        else:
            throttle_raw = float(self._direct.get_axis(2))
            brake_raw = float(self._direct.get_axis(3))
            throttle = (1.0 - throttle_raw) / 2.0
            brake = (1.0 - brake_raw) / 2.0
            button_count = getattr(self._direct, "get_numbuttons", lambda: 0)()
            # G29 Linux/Pygame maps the left paddle to button 4.
            reverse_toggle = (button_count > 4
                              and self._direct.get_button(4) == 1)
        throttle = max(0.0, min(1.0, throttle))
        brake = max(0.0, min(1.0, brake))
        return {
            'steer': 0.0 if abs(steer) < STEER_DEADZONE else steer,
            'throttle': throttle,
            'brake': brake,
            'hand_brake': False,
            'reverse_toggle': reverse_toggle,
        }

    def _refresh(self):
        """Poll the latest message and update the activity window.

        Returns the message dict while the wheel is ACTIVE (in use within
        the last ACTIVE_HOLD_S and the feed is fresh), else None. Safe to
        call more than once per frame (apply + is_active) — idempotent.
        """
        if not self._enabled:
            return None
        if self._direct is not None:
            data = self._direct_snapshot()
            if data is None:
                return None
            now = time.monotonic()
            steer = float(data.get('steer', 0.0))
            moving = (self._last_steer is not None
                      and abs(steer - self._last_steer) > STEER_MOVE_EPS)
            self._last_steer = steer
            engaged = (abs(steer) > STEER_ACTIVE
                       or moving
                       or float(data.get('throttle', 0.0)) > PEDAL_ACTIVE
                       or float(data.get('brake', 0.0)) > PEDAL_ACTIVE
                       or bool(data.get('reverse_toggle', False))
                       or bool(data.get('hand_brake', False)))
            if engaged:
                self._active_until = now + ACTIVE_HOLD_S
            return data if now < self._active_until else None
        return None

    def apply(self, control):
        """
        Overwrite control fields from the latest wheel message — but ONLY
        while the wheel is actively in use (see _refresh). While the wheel
        is idle/centered the control is left untouched so keyboard steer
        (ramped incrementally in ego.py) is not clobbered by the wheel
        node's 50 Hz stream of centered values.
        """
        data = self._refresh()
        if data is None:
            self._last_reverse_toggle_pressed = False
            return
        throttle = max(0.0, min(1.0, float(data.get('throttle', control.throttle))))
        brake = max(0.0, min(1.0, float(data.get('brake', control.brake))))
        control.throttle = 0.0 if throttle < PEDAL_NOISE_DEADZONE else throttle
        target_steer = max(-1.0, min(1.0, float(data.get('steer', control.steer))))
        self._filtered_steer = target_steer
        control.steer = max(-1.0, min(1.0, self._filtered_steer))
        control.brake = 0.0 if brake < PEDAL_NOISE_DEADZONE else brake
        control.hand_brake = bool(data.get('hand_brake', control.hand_brake))
        if 'reverse' in data:
            control.reverse = bool(data['reverse'])
        reverse_toggle_pressed = bool(data.get('reverse_toggle', False))
        if reverse_toggle_pressed and not self._last_reverse_toggle_pressed:
            control.reverse = not control.reverse
        self._last_reverse_toggle_pressed = reverse_toggle_pressed

    def is_active(self):
        """True while the wheel is actively being used (steering beyond
        STEER_ACTIVE, steer in motion, or pedals pressed — held for
        ACTIVE_HOLD_S). per_frame uses this to suppress keyboard steer
        while the wheel is steering; when the wheel is idle the keyboard
        regains full authority."""
        return self._refresh() is not None

    def close(self):
        """Shut down cleanly from the runner's finally, while still in
        normal Python control flow (see _WheelNode.shutdown). Idempotent;
        harmless no-op when disabled / never started (Windows stub path)."""
        if getattr(self, "_closed", False):
            return
        self._closed = True
        if self._ffb_device is not None:
            try:
                import evdev
                self._ffb_device.write(evdev.ecodes.EV_FF,
                                       evdev.ecodes.FF_AUTOCENTER,
                                       0)
            except Exception:
                pass
            try:
                self._ffb_device.close()
            except Exception:
                pass
            self._ffb_device = None
        if self._direct is not None:
            try:
                self._direct.quit()
            except Exception:
                pass
            self._direct = None

    def stop(self):
        """Back-compat alias for close()."""
        self.close()
