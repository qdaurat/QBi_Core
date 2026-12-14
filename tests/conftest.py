"""Shared pytest setup.

Many tests change values in qbi.params to set up a case. The autouse fixture
below puts every parameter back after each test, so no test can leak a
changed calibration or gait setting into the next one.
"""

import copy

import pytest

import qbi.params as params

_NAMES = [n for n in dir(params) if n.isupper()]


@pytest.fixture(autouse=True)
def restore_params():
    saved = {n: copy.deepcopy(getattr(params, n)) for n in _NAMES}
    yield
    for name, value in saved.items():
        current = getattr(params, name)
        # Lists and dicts are restored in place: modules that imported them
        # by name keep the same object.
        if isinstance(current, list):
            current[:] = value
        elif isinstance(current, dict):
            current.clear()
            current.update(value)
        else:
            setattr(params, name, value)


@pytest.fixture
def no_knee_shift(monkeypatch):
    """Run with KNEE_STRAIGHT_DEG = 0, for numbers measured without it."""
    monkeypatch.setattr(params, "KNEE_STRAIGHT_DEG", 0.0)


@pytest.fixture(autouse=True)
def never_the_real_servo_port(monkeypatch):
    """The programs move the robot unless --dry-run. A test that forgets it
    must fail here, not walk a robot it happens to run on."""
    import serial

    real = serial.Serial

    def guarded(port=None, *args, **kwargs):
        if port == params.SERIAL_PORT:
            raise AssertionError(f"a test opened the real servo port {port}: "
                                 f"pass --dry-run")
        return real(port, *args, **kwargs)

    monkeypatch.setattr(serial, "Serial", guarded)
