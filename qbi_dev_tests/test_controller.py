#!/usr/bin/env python3
"""RobotController checks against a fake servo driver. No hardware.

    python3 qbi_dev_tests/test_controller.py

Focused on the startup ramp, which exists for a safety reason and is
otherwise only exercisable by watching a real robot lurch.

Servos run with Goal_Velocity 0 -- unlimited -- because anything less cannot
track a 1.5Hz trot (a limit of 1000 was why the robot jittered in place
instead of walking). The cost is that one command spanning a large angle
executes at full speed, which matters exactly once: the first command after
torque comes on, when the robot's real pose is whatever it was left in.
ramp_from_measured() closes that gap in small steps. These tests pin that
behaviour down.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from qbi_behavior.qbi_controller_teleop import RobotController, CONTROL_DT  # noqa: E402
# Imported for its coordination math only -- module import opens no port.
from qbi_hardware.servo_driver import ServoDriver  # noqa: E402
import qbi_robot_parameters as params  # noqa: E402


class FakeDriver:
    """Records commands; reports a configurable measured pose."""

    def __init__(self, measured=None, unreadable=False):
        self.servo_ids = list(params.SERVO_IDS)
        self.joint_names = params.JOINT_NAMES
        self.speed = params.SERVO_SPEED
        self.commands = []
        self.sync_times = []
        self.baselined = False
        self.polls = 0
        self._measured = measured
        self._unreadable = unreadable

    def measured_degrees(self):
        if self._unreadable:
            return None
        if self._measured is not None:
            return list(self._measured)
        return [0.0] * len(self.servo_ids)

    def command(self, joint_degrees, speed=None, sync_time=None):
        self.commands.append(list(joint_degrees))
        self.sync_times.append(sync_time)
        return joint_degrees

    def poll_one(self):
        self.polls += 1
        return 0, None

    def relax(self):
        pass

    def sync_baseline(self, steps=None):
        self.baselined = True
        return True


def biggest_step(commands):
    """Largest single-joint jump between consecutive commands."""
    worst = 0.0
    for before, after in zip(commands, commands[1:]):
        worst = max(worst, max(abs(b - a) for a, b in zip(before, after)))
    return worst


# -- speed default --------------------------------------------------------

def test_speed_defaults_to_unlimited():
    """0 means no limit on these servos. A positive default silently
    throttles every joint below what a trot needs.

    Lives in qbi_robot_parameters now (it used to be servo_driver's own
    DEFAULT_SPEED constant), so this is also what pins the rename."""
    assert params.SERVO_SPEED == 0


# -- coordinated motion ---------------------------------------------------
#
# Goal_Velocity is an ABSOLUTE rate, so one shared value makes every joint
# turn at the same deg/s and a joint with more travel finishes later. On this
# robot that bent a commanded straight 25mm foot lift into an 8.6mm bow and
# crept the robot forward with zero stride commanded. Sizing each servo's
# velocity to its own travel is the fix; these pin it down.

def test_ticks_request_coordinated_moves_by_default():
    """Every tick must hand the driver a sync_time, and it must be SHORTER
    than the tick so the joints arrive early and hold rather than racing the
    next command's deadline."""
    controller = RobotController(driver=FakeDriver(), verbose=False)
    controller.gait.set_stand(True)
    for _ in range(5):
        controller.step(dt=CONTROL_DT)
    assert controller.driver.sync_times, "no commands were issued"
    for st in controller.driver.sync_times:
        assert st is not None, "a tick went out without coordination"
        assert 0 < st < CONTROL_DT, (
            f"sync_time {st} must leave margin inside the {CONTROL_DT}s tick")


def test_sync_can_be_turned_off_for_ab_testing():
    """--no-sync has to reach the driver, or the A/B is meaningless."""
    controller = RobotController(driver=FakeDriver(), sync_moves=False,
                                 verbose=False)
    controller.gait.set_stand(True)
    for _ in range(5):
        controller.step(dt=CONTROL_DT)
    assert all(st is None for st in controller.driver.sync_times), \
        "sync_moves=False still asked the driver to coordinate"


def test_sync_velocity_is_proportional_to_travel():
    """The actual coordination math: a joint with twice the travel gets
    twice the velocity, so both land at the same instant."""
    driver = ServoDriver.__new__(ServoDriver)
    driver._last_steps = [1000, 1000, 1000]
    speeds = driver._sync_speeds([1000, 1100, 1300], sync_time=0.5,
                                 base_speed=params.SERVO_SPEED)
    assert speeds[1] == 200, speeds        # 100 steps / 0.5s
    assert speeds[2] == 600, speeds        # 300 steps / 0.5s
    assert speeds[2] / speeds[1] == 3.0, "velocity must track travel exactly"


def test_stationary_joints_keep_full_holding_authority():
    """A joint that is not moving must NOT get a scaled-down velocity.

    Velocity is a limit, not a demand: scaling a still joint towards zero
    does not hold it, it makes it soft. Measured on hardware -- a stationary
    hip_aa given velocity 1 sagged 0.33deg, because correcting even that
    would have taken 3.7 seconds."""
    driver = ServoDriver.__new__(ServoDriver)
    driver._last_steps = [1000, 1000]
    speeds = driver._sync_speeds([1000, 1300], sync_time=0.5, base_speed=0)
    assert speeds[0] == 0, (
        f"stationary joint got {speeds[0]}, expected the base speed")
    assert speeds[1] == 600, speeds


# -- the startup ramp -----------------------------------------------------

def test_ramp_starts_from_the_measured_pose():
    """First command must match where the robot actually IS, not where the
    gait wishes it were -- that is the whole point."""
    measured = [30.0] * 12
    controller = RobotController(driver=FakeDriver(measured=measured),
                                 ramp_seconds=0.2, verbose=False)
    controller.ramp_from_measured()

    first = controller.driver.commands[0]
    assert max(abs(f - m) for f, m in zip(first, measured)) < 5.0, (
        f"ramp opened at {first[:3]}... but the servos were at "
        f"{measured[:3]}... -- that gap executes at full speed")


def test_ramp_ends_at_the_gait_pose():
    controller = RobotController(driver=FakeDriver(measured=[30.0] * 12),
                                 ramp_seconds=0.2, verbose=False)
    controller.ramp_from_measured()

    target = controller.joint_angles(controller.gait.update(dt=0.0))
    last = controller.driver.commands[-1]
    assert max(abs(l - t) for l, t in zip(last, target)) < 1e-6, (
        "ramp did not finish at the gait's starting pose")


def test_ramp_breaks_a_big_move_into_small_ones():
    """The safety property: no single command may span a large angle, since
    at unlimited speed a large commanded step IS a lurch."""
    measured = [80.0] * 12   # a long way from the gait's sit pose
    controller = RobotController(driver=FakeDriver(measured=measured),
                                 ramp_seconds=1.0, verbose=False)
    controller.ramp_from_measured()

    commands = [measured] + controller.driver.commands
    step = biggest_step(commands)
    assert step < 5.0, (
        f"largest single step was {step:.1f}deg -- too big to be safe at "
        f"unlimited speed")
    assert len(controller.driver.commands) > 10, "ramp was too coarse"


def test_ramp_is_skipped_when_servos_cannot_be_read():
    """Ramping toward a pose we only half-know is worse than not ramping;
    the operator gets told instead."""
    controller = RobotController(driver=FakeDriver(unreadable=True),
                                 ramp_seconds=0.2, verbose=False)
    assert controller.ramp_from_measured() is False
    assert controller.driver.commands == []


def test_ramp_is_a_noop_in_a_dry_run():
    controller = RobotController(driver=None, ramp_seconds=1.0, verbose=False)
    assert controller.ramp_from_measured() is True


def test_ramp_can_be_disabled():
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    controller.ramp_from_measured()
    assert controller.driver.commands == []


def test_run_ramps_before_the_first_loop_command():
    """The ramp has to happen inside run(), not be left to callers to
    remember -- forgetting it is a lurch, and every behavior calls run()."""
    measured = [60.0] * 12
    controller = RobotController(driver=FakeDriver(measured=measured),
                                 ramp_seconds=0.3, verbose=False)
    controller.run(duration=0.1)

    commands = [measured] + controller.driver.commands
    assert biggest_step(commands) < 5.0, (
        "run() issued a large jump -- the startup ramp did not happen")


# -- the loop still behaves ----------------------------------------------

def test_step_commands_twelve_angles():
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    angles = controller.step()
    assert len(angles) == 12
    assert controller.driver.commands[-1] == angles


def test_servo_samples_reach_the_safety_monitor():
    """on_servo_sample is the hook servo watchers extend. If an
    override forgets to call super(), the monitor silently stops being fed
    and overheat / fault-flag / dropout detection quietly dies."""
    class SpyMonitor:
        def __init__(self):
            self.samples = 0

        def note_servo(self, index, state):
            self.samples += 1

        def update(self, gait=None, now=None):
            from qbi_monitor.safety import Verdict
            return Verdict()

    monitor = SpyMonitor()
    controller = RobotController(driver=FakeDriver(), monitor=monitor,
                                 ramp_seconds=0.0, verbose=False)
    for _ in range(6):
        controller.step()
    assert monitor.samples == 6, (
        f"monitor got {monitor.samples} samples over 6 ticks")


def test_step_polls_one_servo_per_tick():
    """Round-robin telemetry: one read per tick keeps the 50Hz budget."""
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    for _ in range(5):
        controller.step()
    assert controller.driver.polls == 5


def test_relaxed_controller_sends_nothing():
    """While the safety monitor holds torque off, the bus must stay quiet."""
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    controller.relaxed = True
    assert controller.step() is not None or True
    assert controller.driver.commands == []


def main():
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    passed = 0
    for test in tests:
        try:
            test()
        except AssertionError as exc:
            print(f"  FAIL  {test.__name__}\n        {exc}")
        except Exception as exc:  # noqa: BLE001 - report, don't hide
            print(f"  ERROR {test.__name__}\n        {type(exc).__name__}: {exc}")
        else:
            print(f"  PASS  {test.__name__}")
            passed += 1
    print(f"\n{passed}/{len(tests)} passed.")
    return 0 if passed == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
