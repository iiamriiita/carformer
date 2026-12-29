from types import SimpleNamespace

import Scenarios.common.wheel_input as wheel_input_module
from Scenarios.common.wheel_input import WheelInput


def test_sensodrive_uses_direct_pygame(monkeypatch):
    joystick = SimpleNamespace(
        init=lambda: None,
        quit=lambda: None,
        get_name=lambda: "SensoDrive Virtual Wheel",
    )
    pygame_stub = SimpleNamespace(
        joystick=SimpleNamespace(
            get_init=lambda: True,
            init=lambda: None,
            get_count=lambda: 1,
            Joystick=lambda index: joystick,
        )
    )

    monkeypatch.setattr(wheel_input_module, "pygame", pygame_stub)

    wheel = WheelInput()
    wheel.start()

    assert wheel._direct is joystick
    assert wheel._direct_sensodrive is True


def test_reverse_pedal_toggles_once_per_press_and_preserves_keyboard_state():
    wheel = WheelInput(enabled=False)
    messages = iter([
        {'reverse_toggle': True},
        {'reverse_toggle': True},
        {'reverse_toggle': False},
        {'reverse_toggle': True},
    ])
    wheel._refresh = lambda: next(messages)
    control = SimpleNamespace(
        throttle=0.0,
        steer=0.0,
        brake=0.0,
        hand_brake=False,
        reverse=False,
    )

    wheel.apply(control)
    assert control.reverse is True

    wheel.apply(control)
    assert control.reverse is True

    wheel.apply(control)
    assert control.reverse is True

    wheel.apply(control)
    assert control.reverse is False


def test_apply_clears_neutral_pedal_noise():
    wheel = WheelInput(enabled=False)
    wheel._refresh = lambda: {
        'throttle': 0.8,
        'brake': 0.000015,
        'steer': 0.0,
        'hand_brake': False,
    }
    control = SimpleNamespace(
        throttle=0.0,
        steer=0.0,
        brake=0.0,
        hand_brake=False,
        reverse=False,
    )

    wheel.apply(control)

    assert control.throttle == 0.8
    assert control.brake == 0.0


def test_direct_snapshot_applies_steering_offset_and_scale():
    wheel = WheelInput(enabled=True)
    wheel._direct = SimpleNamespace(
        get_axis=lambda axis: ( -0.3509 if axis == 0 else 1.0),
        get_button=lambda button: 0,
    )
    wheel._steer_offset = -0.3509
    wheel._steer_scale = 1.0

    data = wheel._direct_snapshot()

    assert abs(data['steer']) < 0.02


def test_sensodrive_direct_axes_are_neutral_when_released():
    wheel = WheelInput(enabled=True)
    wheel._direct_sensodrive = True
    axes = [-0.005, -0.949, -1.0, -1.0]
    wheel._direct = SimpleNamespace(
        get_axis=lambda axis: axes[axis],
    )

    data = wheel._direct_snapshot()

    assert data['steer'] == 0.0
    assert data['throttle'] < 0.05
    assert data['brake'] == 0.0
    assert data['reverse_toggle'] is False


def test_sensodrive_direct_pedals_and_reverse_axis():
    wheel = WheelInput(enabled=True)
    wheel._direct_sensodrive = True
    axes = [0.0, 1.0, 1.0, 1.0]
    wheel._direct = SimpleNamespace(
        get_axis=lambda axis: axes[axis],
    )

    data = wheel._direct_snapshot()

    assert data['throttle'] == 1.0
    assert data['brake'] == 1.0
    assert data['reverse_toggle'] is True
