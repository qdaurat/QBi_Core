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

from qbi_behavior.qbi_controller_teleop import (  # noqa: E402
    RobotController, build_parser, CONTROL_DT, CONTROL_HZ)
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
        index = self.polls % len(self.servo_ids)
        self.polls += 1
        return index, None

    def poll_group(self):
        group = params.SERVO_CHAINS[list(params.SERVO_CHAINS)[self.polls % 4]]
        self.polls += 1
        return [(index, None) for index in group]

    def relax(self):
        pass

    def sync_baseline(self, steps=None):
        self.baselined = True
        return True


class FakePad:
    """A gamepad, frozen. Duck-types the slice of JoystickHandler that
    RobotController._read_input() actually reaches for."""

    connected = True

    def __init__(self, **axes):
        self.axes = {"left_x": 0.0, "left_y": 0.0, "right_x": 0.0}
        self.axes.update(axes)
        self.buttons = {}
        self.edges = set()

    def axis(self, name):
        return self.axes.get(name, 0.0)

    def button(self, name):
        return self.buttons.get(name, False)

    def was_pressed(self, name):
        if name in self.edges:
            self.edges.discard(name)
            return True
        return False

    def start(self):
        return True

    def stop(self):
        pass


class FakeVoice:
    def __init__(self):
        self.barks = 0

    def bark(self, force=False):
        self.barks += 1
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

def test_ticks_request_coordinated_moves_when_enabled():
    """Every tick must hand the driver a sync_time, and it must be SHORTER
    than the tick so the joints arrive early and hold rather than racing the
    next command's deadline.

    Driven off an explicit fraction rather than whatever SYNC_MOVE_FRACTION
    happens to be set to today -- that is a tuning knob and this is the
    mechanism. test_zero_sync_fraction_reads_as_off covers the 0 case."""
    controller = RobotController(driver=FakeDriver(), verbose=False)
    controller.gait.set_stand(True)
    original = params.SYNC_MOVE_FRACTION
    params.SYNC_MOVE_FRACTION = 0.5
    try:
        for _ in range(5):
            controller.step(dt=CONTROL_DT)
    finally:
        params.SYNC_MOVE_FRACTION = original
    assert controller.driver.sync_times, "no commands were issued"
    for st in controller.driver.sync_times:
        assert st is not None, "a tick went out without coordination"
        assert 0 < st < CONTROL_DT, (
            f"sync_time {st} must leave margin inside the {CONTROL_DT}s tick")


def test_zero_sync_fraction_reads_as_off():
    """SYNC_MOVE_FRACTION = 0 has to reach the driver as None, not as 0.0.

    The driver treats both alike, so this is not a behaviour bug -- it is an
    OBSERVABILITY one. 0.0 looks like a coordinated move whose deadline is
    zero, so nothing downstream (and nothing on the banner) could tell the
    operator that coordination was switched off. It is currently 0 in
    qbi_robot_parameters, which is exactly when it matters."""
    controller = RobotController(driver=FakeDriver(), verbose=False)
    original = params.SYNC_MOVE_FRACTION
    params.SYNC_MOVE_FRACTION = 0.0
    try:
        assert controller._sync_time(CONTROL_DT) is None
    finally:
        params.SYNC_MOVE_FRACTION = original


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


# -- stick -> robot mapping -----------------------------------------------
#
# Every one of these is a sign that can be inverted without anything
# crashing: the robot just walks or leans the wrong way, which reads as a
# mechanical problem rather than a mapping one. The gait engine's frame is
# REP-103 (+x forward, +y left, +z up) and the sticks are screen-flavoured
# (+1 up, +1 right), so the conversions genuinely do not all go the same way.

def drive(pad, ticks=1):
    controller = RobotController(joystick=pad, ramp_seconds=0.0, verbose=False)
    controller.gait.set_stand(True)
    for _ in range(ticks):
        controller.step(dt=CONTROL_DT)
    return controller


def test_left_stick_up_walks_forward():
    assert drive(FakePad(left_y=1.0)).gait._target_stride > 0


def test_left_stick_left_strafes_left():
    """Stick left reads -1; the gait engine's strafe is +1 for LEFT, because
    it speaks the +y-is-left frame. So this one is negated, and getting it
    wrong sends the robot away from the stick."""
    assert drive(FakePad(left_x=-1.0)).gait._target_strafe > 0
    assert drive(FakePad(left_x=+1.0)).gait._target_strafe < 0


def test_right_stick_right_turns_right():
    """set_command's turn is the documented odd one out: +1 is RIGHT, which
    is a negative yaw rate. Kept that way because the vision behaviors steer
    through it -- so the stick passes straight through, unnegated."""
    assert drive(FakePad(right_x=1.0)).gait._target_turn > 0


def test_right_stick_vertical_does_nothing():
    """Explicitly unmapped, so nothing may quietly start reading it."""
    pad = FakePad()
    pad.axes["right_y"] = 1.0
    controller = drive(pad)
    assert controller.gait._target_stride == 0.0
    assert controller.gait._target_turn == 0.0
    assert controller.gait._target_strafe == 0.0


# -- idling ----------------------------------------------------------------

def idle_joint_motion(march_in_place):
    """Largest joint move between two consecutive ticks of a settled,
    standing robot with the sticks centred, in degrees."""
    controller = RobotController(driver=FakeDriver(), joystick=FakePad(),
                                 march_in_place=march_in_place,
                                 ramp_seconds=0.0, verbose=False)
    controller.gait.set_stand(True)
    for _ in range(400):
        controller.step(dt=CONTROL_DT)
    controller.driver.commands.clear()
    for _ in range(200):
        controller.step(dt=CONTROL_DT)
    return biggest_step(controller.driver.commands)


def test_teleop_stands_still_when_nothing_is_commanded():
    """Marching in place was a tuning aid and is off here now: the bus must
    see one unchanging pose while the sticks are centred.

    Compared against the SAME controller with marching on rather than an
    absolute epsilon. Idle is not bit-exact -- the height blend converges
    geometrically and is still creeping by nanodegrees -- so the honest
    statement is "orders of magnitude below a real step", and the marching
    run is what supplies the scale.
    """
    still = idle_joint_motion(march_in_place=False)
    stepping = idle_joint_motion(march_in_place=True)
    assert stepping > 0.5, (
        f"the marching reference only moved {stepping:.4f}deg/tick -- it is "
        f"not a meaningful yardstick, so this test proves nothing")
    assert still < stepping / 1000.0, (
        f"idle moved {still:.6f}deg/tick against a marching robot's "
        f"{stepping:.3f} -- the legs are still cycling")


def test_the_keyboard_tool_stands_still_by_default():
    """Since 2026-12-11 qbi_keyboard_teleop no longer opts into marching in
    place: with nothing pressed the robot stands still, as with the pad.
    --march-in-place still turns it on for a run."""
    from qbi_behavior.qbi_keyboard_teleop import main as keyboard_main
    import inspect
    source = inspect.getsource(keyboard_main)
    assert '"march_in_place": True' not in source, (
        "qbi_keyboard_teleop turns marching on again")
    parser = build_parser()
    assert parser.parse_args([]).march_in_place is params.MARCH_IN_PLACE is False
    assert parser.parse_args(["--march-in-place"]).march_in_place is True


def test_march_default_comes_from_params():
    assert build_parser().parse_args([]).march_in_place is params.MARCH_IN_PLACE


# -- L2, the pose modifier -------------------------------------------------

def posing(**axes):
    pad = FakePad(**axes)
    pad.buttons["l2"] = True
    return drive(pad)


def test_l2_stops_the_robot_walking():
    """"Static gesture" means static. A 8-12deg tilt on top of a full-stride
    trot is a leg reaching past where it can go, and the safe-range sweep
    that guards the pose envelope assumes zero stride."""
    controller = posing(left_x=1.0, left_y=1.0, right_x=1.0)
    assert controller.gait._target_stride == 0.0
    assert controller.gait._target_turn == 0.0
    assert controller.gait._target_strafe == 0.0
    assert controller.pose_mode is True


def test_l2_left_stick_up_tilts_forward():
    """Forward = nose down = POSITIVE pitch about +y."""
    roll, pitch, yaw = posing(left_y=1.0).gait._target_pose
    assert pitch > 0 and roll == 0 and yaw == 0


def test_l2_left_stick_left_tilts_left():
    """Tilt left = the LEFT side drops. +roll LIFTS the left side, so tilting
    left is NEGATIVE roll -- and stick-left is already -1, so it passes
    through unnegated. Two sign flips that cancel, which is exactly the kind
    of thing that gets 'simplified' wrong."""
    roll, pitch, yaw = posing(left_x=-1.0).gait._target_pose
    assert roll < 0 and pitch == 0 and yaw == 0


def test_l2_right_stick_left_rotates_left():
    """Rotate left = counter-clockwise = POSITIVE yaw. Stick-left is -1, so
    this one IS negated -- unlike the roll above."""
    roll, pitch, yaw = posing(right_x=-1.0).gait._target_pose
    assert yaw > 0 and roll == 0 and pitch == 0


def test_releasing_l2_commands_level_again():
    pad = FakePad(left_y=1.0)
    pad.buttons["l2"] = True
    controller = RobotController(joystick=pad, ramp_seconds=0.0, verbose=False)
    controller.gait.set_stand(True)
    controller.step(dt=CONTROL_DT)
    assert controller.gait._target_pose[1] > 0

    pad.buttons["l2"] = False
    controller.step(dt=CONTROL_DT)
    assert controller.gait._target_pose == (0.0, 0.0, 0.0)
    assert controller.pose_mode is False
    assert controller.gait._target_stride > 0, "walking did not resume"


def test_pose_never_reaches_the_bus_as_a_step():
    """The commanded pose zeroes in one tick when L2 is released; the pose
    the LEGS see must not. This is the same property test_gait_engine pins
    inside the engine, checked here at the joint angles the bus actually
    gets."""
    pad = FakePad(left_x=1.0, left_y=1.0, right_x=1.0)
    pad.buttons["l2"] = True
    controller = RobotController(driver=FakeDriver(), joystick=pad,
                                 ramp_seconds=0.0, verbose=False)
    controller.gait.set_stand(True)
    for _ in range(400):
        controller.step(dt=CONTROL_DT)

    pad.buttons["l2"] = False
    controller.driver.commands.clear()
    for _ in range(100):
        controller.step(dt=CONTROL_DT)
    step = biggest_step(controller.driver.commands)
    # The left stick stays in the corner, so after the release the robot
    # WALKS at full stride+turn+strafe, and the biggest tick in this window
    # is that walk's own swing, not the release: 5.13deg on the crawl at
    # STAND_HEIGHT 140 and 5.35 at 170 (2026-12-11, legs straighter). A step
    # from the pose itself would be ~the whole tilt at once, far above this.
    assert step < 6.0, (
        f"releasing the pose jumped a joint {step:.1f}deg in one tick")


# -- CIRCLE, the bark ------------------------------------------------------

def test_one_press_is_one_bark():
    """CIRCLE is a one-shot, not a latch. Holding the button down, or just
    the 50Hz loop ticking on afterwards, must not turn one press into a
    stream -- was_pressed() consumes the edge and nothing repeats."""
    voice = FakeVoice()
    pad = FakePad()
    controller = RobotController(joystick=pad, voice=voice, ramp_seconds=0.0,
                                 verbose=False)
    pad.edges.add("circle")
    controller.step(dt=CONTROL_DT)
    assert voice.barks == 1, "the press should bark immediately"

    for _ in range(int(10.0 * CONTROL_HZ)):        # ten seconds of ticks
        controller.step(dt=CONTROL_DT)
    assert voice.barks == 1, (
        f"{voice.barks} barks from a single press -- CIRCLE is latching")


def test_a_second_press_barks_again():
    """The flip side: the guard must not swallow a deliberate second press."""
    voice = FakeVoice()
    controller = RobotController(voice=voice, ramp_seconds=0.0, verbose=False)
    assert controller.bark(now=0.0) is True
    assert controller.bark(now=params.BARK_MIN_GAP_S + 0.01) is True
    assert voice.barks == 2


def test_mashing_circle_does_not_overlap_barks():
    """Playback is fire-and-forget in a detached process, so two barks fired
    close together really would play over each other. The gap is set just
    past the length of the sound."""
    voice = FakeVoice()
    controller = RobotController(voice=voice, ramp_seconds=0.0, verbose=False)
    now = 0.0
    for _ in range(20):                            # mash it, 20 times in 1s
        controller.bark(now=now)
        now += 0.05
    assert voice.barks == 1, f"{voice.barks} overlapping barks from a mash"
    assert params.BARK_MIN_GAP_S > 1.03, (
        "the gap must exceed the length of sounds/dog-bark.mp3 (1.03s) or "
        "two barks can still overlap")


def test_bark_without_a_voice_does_not_explode():
    """--no-voice, or no speaker plugged in. A dry run must still work."""
    controller = RobotController(ramp_seconds=0.0, verbose=False)
    assert controller.bark(now=0.0) is False       # nothing played
    controller.bark(now=99.0)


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
    and overheat / fault-flag / dropout detection quietly dies.

    Each poll is one chain's sync-read, so it must deliver EVERY servo of
    that chain, and four polls must cover all twelve joints exactly once."""
    class SpyMonitor:
        def __init__(self):
            self.indices = []

        def note_servo(self, index, state):
            self.indices.append(index)

        def update(self, gait=None, now=None):
            from qbi_monitor.safety import Verdict
            return Verdict()

    monitor = SpyMonitor()
    controller = RobotController(driver=FakeDriver(), monitor=monitor,
                                 ramp_seconds=0.0, verbose=False)
    polls = len(params.SERVO_CHAINS)
    ticks = polls * params.SERVO_POLL_EVERY_N_TICKS
    for _ in range(ticks):
        controller.step()
    assert sorted(monitor.indices) == list(range(12)), (
        f"{polls} polls over {ticks} ticks fed the monitor {monitor.indices}, "
        f"expected each of the 12 joints once")

def test_telemetry_polls_slower_than_the_commands():
    """Reads are throttled to one servo every SERVO_POLL_EVERY_N_TICKS.

    Position writes ARE the gait, so they go every tick. Reads only feed the
    safety monitor, and temperature does not move in 20ms -- so they run
    slower and leave the bus budget to the commands.
    """
    every = params.SERVO_POLL_EVERY_N_TICKS
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    ticks = 5 * every
    for _ in range(ticks):
        controller.step()
    assert controller.driver.polls == 5, (
        f"{controller.driver.polls} polls over {ticks} ticks, expected 5")


def test_commands_still_go_out_every_single_tick():
    """THE invariant the throttle must not break. Slowing telemetry is free;
    slowing the position writes would slow the gait itself."""
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    controller.gait.set_stand(True)
    ticks = 4 * params.SERVO_POLL_EVERY_N_TICKS
    for _ in range(ticks):
        controller.step()
    assert len(controller.driver.commands) == ticks, (
        f"{len(controller.driver.commands)} commands over {ticks} ticks -- "
        f"the telemetry throttle is starving the gait")


def test_every_servo_still_comes_round():
    """Round-robin, so a slower poll must still visit all 12 -- otherwise a
    dead servo at the wrong index would never be sampled at all."""
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    n = len(controller.driver.servo_ids)
    for _ in range(n * params.SERVO_POLL_EVERY_N_TICKS):
        controller.step()
    assert set(controller._reads_by_servo) == set(range(n)), (
        f"only sampled {sorted(controller._reads_by_servo)} of {n} servos")


def test_relaxed_controller_sends_nothing():
    """While the safety monitor holds torque off, the bus must stay quiet."""
    controller = RobotController(driver=FakeDriver(), ramp_seconds=0.0,
                                 verbose=False)
    controller.relaxed = True
    assert controller.step() is not None or True
    assert controller.driver.commands == []


def test_servo_log_gets_every_sample_with_its_commanded_angle():
    """--servo-log: each polled sample is logged next to the angle its joint
    was last commanded, which is what turns a CSV into "this knee was told
    -60 and sat at -40 with load pinned" after a run."""
    class SpyLog:
        def __init__(self):
            self.rows = []

        def write(self, index, state, tick=0, commanded_deg=None):
            self.rows.append((index, commanded_deg))

    log = SpyLog()
    controller = RobotController(driver=FakeDriver(), servo_log=log,
                                 ramp_seconds=0.0, verbose=False)
    controller.step()
    sent = controller.driver.commands[-1]
    first_chain = list(params.SERVO_CHAINS.values())[0]
    assert [i for i, _ in log.rows] == first_chain, log.rows
    for index, commanded in log.rows:
        assert commanded == sent[index], (index, commanded, sent[index])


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
