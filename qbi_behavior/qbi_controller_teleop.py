#!/usr/bin/env python3
"""Drive the robot. This is the script you run to make QBi move.

    python3 -m qbi_behavior.qbi_controller_teleop              # dry run, no servos
    python3 -m qbi_behavior.qbi_controller_teleop --hardware   # actually move
    python3 -m qbi_behavior.qbi_controller_teleop --hardware --imu

Gamepad (optional -- without one, use --stride/--turn to drive open-loop):
    left stick Y   forward / backward
    right stick X  turn
    CROSS          stand / sit toggle
    OPTIONS        relax (torque off) and quit

The loop is a fixed 50Hz: joystick -> gait engine -> IK -> servo bus.
"""

import argparse
import math
import signal
import sys
import time

from qbi_hardware.gait_engine import GaitEngine, SWING_ORDER
from qbi_hardware.ik_solver import QBiKinematics
import qbi_robot_parameters as params

# Loop rate lives in qbi_robot_parameters with everything else tunable;
# imported by name here so the code below still reads as CONTROL_DT, and so
# the behaviour scripts that do `from ... import CONTROL_DT` keep working.
from qbi_robot_parameters import CONTROL_HZ, CONTROL_DT  # noqa: E402

# Largest angle any single joint may be asked to move in one command during
# the startup ramp. Servos run unlimited, so a commanded step IS executed at
# full speed -- keeping each step small is what makes that safe.
MAX_RAMP_STEP_DEG = 2.0


class RobotController:
    """Ties gamepad + gait engine + IK + servo bus into one 50Hz loop."""

    def __init__(self, driver=None, joystick=None, imu=None, monitor=None,
                 stand_height=params.STAND_HEIGHT_MM, body_shift_y_mm=None,
                 stance_x_offset_mm=None, ramp_seconds=1.5,
                 sync_moves=True, verbose=True):
        self.driver = driver          # None => dry run
        self.joystick = joystick      # None => no gamepad
        self.imu = imu                # None => no IMU
        self.monitor = monitor        # None => no safety supervision
        self.verbose = verbose

        self.ik = QBiKinematics()
        gait_kwargs = {}
        if body_shift_y_mm is not None:
            gait_kwargs['body_shift_y_mm'] = body_shift_y_mm
        if stance_x_offset_mm is not None:
            gait_kwargs['stance_x_offset_mm'] = stance_x_offset_mm
        self.gait = GaitEngine(stand_height_mm=stand_height, **gait_kwargs)
        # Seconds spent easing from the servos' measured pose to the gait's
        # first pose at startup. See ramp_from_measured().
        self.ramp_seconds = ramp_seconds

        # Coordinated motion. Each tick, every joint gets its OWN
        # Goal_Velocity sized so they all finish together inside the tick,
        # instead of one shared rate that lets a short-travel joint park
        # early while a long-travel one is still moving. That mismatch is
        # what bent the commanded straight-line foot lift into a loop and
        # walked the robot forward with no stride commanded -- see
        # params.SYNC_MOVE_FRACTION for the measurements.
        self.sync_moves = sync_moves

        # Open-loop fallback when there's no gamepad attached.
        self.manual_stride = 0.0
        self.manual_turn = 0.0

        self.running = False
        self.tick = 0
        self._last_report = 0.0

        # Set when the safety monitor has torque off. While latched, the loop
        # keeps ticking (so the monitor can decide to retry) but sends nothing
        # to the bus.
        self.halted = False
        self.relaxed = False

    # -- one tick ----------------------------------------------------------

    def joint_angles(self, foot_targets):
        """Run IK on all 4 legs -> flat list of 12 joint angles in degrees."""
        angles = []
        for leg, (x, y, z) in enumerate(foot_targets):
            angles.extend(self.ik.solve_leg_ik(x, y, z, leg))
        return angles

    def step(self, dt=CONTROL_DT):
        """Advance one control tick. Returns the 12 joint angles commanded.

        Returns None while the safety monitor has torque off -- nothing is
        sent to the bus in that state.
        """
        self._read_input()

        foot_targets = self.gait.update(dt=dt)
        angles = self.joint_angles(foot_targets)

        if self.driver is not None and not self.relaxed:
            # sync_time is a FRACTION of the tick so the joints arrive early
            # and hold, rather than racing the next command's deadline.
            self.driver.command(
                angles,
                sync_time=(dt * params.SYNC_MOVE_FRACTION
                           if self.sync_moves and dt > 0 else None))
            # One servo per tick keeps the bus fast enough for 50Hz while
            # still refreshing every joint's state ~4x/second. The monitor
            # consumes the same sample rather than issuing its own reads.
            index, state = self.driver.poll_one()
            self.on_servo_sample(index, state)

        if self.monitor is not None and not self._supervise():
            self.tick += 1
            return None

        self.tick += 1
        return angles

    def _supervise(self):
        """Run the safety monitor. Returns False if torque is currently off."""
        from qbi_monitor.safety import Action

        verdict = self.monitor.update()

        if verdict.action is Action.CONTINUE:
            if verdict.resume and self.relaxed:
                self._resume_after_fault()
            return not self.relaxed

        if not self.relaxed:
            # Fault: torque off IMMEDIATELY. No crouch, no back-off -- the
            # robot drops where it stands and the operator picks it up.
            self._relax_now(verdict.reason)

        if verdict.action is Action.HALT:
            self.halted = True
            self.running = False
        return False

    def _relax_now(self, reason):
        self.relaxed = True
        if self.driver is not None:
            self.driver.relax()
        print(f"  !! torque OFF: {reason}")

    def _resume_after_fault(self):
        """Re-enable torque without letting the servos snap.

        The stale goal position may be far from where the robot actually
        came to rest, so we hand the driver the servos' *measured* positions
        first and let the gait blend out from there.
        """
        self.relaxed = False
        if self.driver is None:
            return

        current = self.driver.measured_degrees()
        if current is not None:
            self.driver.command(current)

        # Come back sitting, not standing -- a fault means we don't trust
        # the robot's footing, so the lowest, most stable pose is right.
        self.gait.set_stand(False)
        self.gait.set_command(0.0, 0.0)
        print("  -> torque back ON, resuming from measured positions")

    def ramp_from_measured(self, seconds=None):
        """Ease from where the servos actually ARE to the gait's first pose.

        Servos run unlimited (Goal_Velocity 0) so the gait can track a trot;
        the price is that a single command spanning a large angle executes at
        full speed. That is only dangerous once -- the first command after
        torque comes on, when the robot's real pose is whatever it was left
        in and the gait's is a fresh sit.

        So interpolate: read the measured angles, then walk them to the gait
        target over `seconds`, writing each intermediate step. Every
        individual move is then small, and full speed across a small angle is
        harmless.

        No-op in a dry run, and skipped (with a warning) if any servo fails
        to report -- ramping toward a pose we only half-know is worse than
        letting the operator decide.
        """
        seconds = self.ramp_seconds if seconds is None else seconds
        if self.driver is None or seconds <= 0:
            return True

        start = self.driver.measured_degrees()
        if start is None:
            print("  !! could not read every servo -- skipping the startup "
                  "ramp.\n     Servos may snap to the first pose. Hold the "
                  "robot, or fix the bus first.")
            return False

        target = self.joint_angles(self.gait.update(dt=0.0))
        biggest = max(abs(t - s) for s, t in zip(start, target))

        # Step count comes from whichever is STRICTER: the requested duration,
        # or the cap on how far any joint may move in one command. Duration
        # alone is not enough -- a short ramp across a wide gap still makes
        # each increment large, and at unlimited speed a large increment is
        # the very lurch being avoided.
        steps = max(1,
                    int(seconds * CONTROL_HZ),
                    math.ceil(biggest / MAX_RAMP_STEP_DEG))
        self._say(f"ramping to the start pose over {steps * CONTROL_DT:.1f}s "
                  f"({steps} steps, largest joint move {biggest:.0f}deg)")

        # Coordinated moves need to know where the joints already are, and
        # the very first command has no previous one to measure travel from.
        # Seeding it here means the ramp itself is coordinated too, instead
        # of the first tick silently falling back to a shared velocity.
        self.driver.sync_baseline()

        # Range starts at 0, so the FIRST command is exactly where the servos
        # already are: torque engages against the robot's real pose before
        # anything is asked to move.
        sync_time = (CONTROL_DT * params.SYNC_MOVE_FRACTION
                     if self.sync_moves else None)
        for step in range(steps + 1):
            blend = step / steps
            self.driver.command([s + (t - s) * blend
                                 for s, t in zip(start, target)],
                                sync_time=sync_time)
            time.sleep(CONTROL_DT)
        return True

    def on_servo_sample(self, index, state):
        """One servo's telemetry, once per tick from the round-robin poll.

        The extension point for anything that wants to watch the servos while
        the gait runs. Overrides must call super() or the safety monitor
        stops being fed, which silently disables overheat, fault-flag and
        bus-dropout detection.
        """
        if self.monitor is not None:
            self.monitor.note_servo(index, state)

    def _read_input(self):
        if self.joystick is None or not self.joystick.connected:
            self.gait.set_command(self.manual_stride, self.manual_turn)
            return

        self.gait.set_command(self.joystick.axis("left_y"),
                              self.joystick.axis("right_x"))

        if self.joystick.was_pressed("cross"):
            standing = self.gait.toggle_stand()
            self._say("standing up" if standing else "sitting down")

        if self.joystick.was_pressed("options"):
            self._say("OPTIONS pressed -- stopping")
            self.running = False

    # -- the loop ----------------------------------------------------------

    def run(self, duration=None):
        """Run the control loop until Ctrl+C, OPTIONS, or `duration` seconds."""
        self._print_banner()

        # Before the loop's first command goes out: servos run unlimited, so
        # close whatever gap exists between where the robot actually is and
        # where the gait wants it, gradually.
        self.ramp_from_measured()

        self.running = True
        started = time.monotonic()
        next_tick = started

        try:
            while self.running:
                now = time.monotonic()
                if duration is not None and now - started >= duration:
                    break

                self.step()

                # Fixed-rate scheduling against an absolute deadline, so a
                # slow tick doesn't permanently shift the whole cadence.
                next_tick += CONTROL_DT
                sleep_for = next_tick - time.monotonic()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                else:
                    # Fell behind; resync rather than spiral.
                    next_tick = time.monotonic()

                if self.verbose:
                    self._maybe_report()
        except KeyboardInterrupt:
            print("\ninterrupted")
        finally:
            self.running = False

    def sit_and_stop(self):
        """Lower the robot gently, then leave the servos holding a sane pose."""
        if self.driver is None or self.relaxed or self.halted:
            # Torque is already off (or deliberately killed by a fault) --
            # re-energising 12 servos just to sit down would undo exactly
            # what the safety monitor decided.
            return
        self._say("sitting down before shutdown")
        self.gait.set_command(0.0, 0.0)
        self.gait.set_stand(False)
        # ~1.5s of ticks is enough for the height blend to converge.
        for _ in range(int(1.5 * CONTROL_HZ)):
            foot_targets = self.gait.update(dt=CONTROL_DT)
            self.driver.command(self.joint_angles(foot_targets))
            time.sleep(CONTROL_DT)

    # -- output ------------------------------------------------------------

    def _print_banner(self):
        mode = "HARDWARE" if self.driver else "DRY RUN (no servos)"
        pad = "gamepad" if (self.joystick and self.joystick.connected) else "no gamepad"
        imu = "IMU on" if self.imu else "IMU off"
        print(f"\nQBi controller: {mode} | {pad} | {imu} | "
              f"{CONTROL_HZ:.0f}Hz | walk")
        # Sign is easy to get backwards, so spell the direction out rather
        # than printing a signed number: NEGATIVE plants the feet behind the
        # hip axis (body sits forward over them), POSITIVE plants them ahead.
        offset = self.gait.stance_x_offset_mm
        where = "behind" if offset < 0 else "ahead of"
        print(f"  stance: feet {abs(offset):.0f}mm {where} the hip axis, "
              f"body sways +-{self.gait.body_shift_y_mm:.0f}mm sideways")
        print(f"  swing order: {' -> '.join(SWING_ORDER)} "
              f"at {self.gait.frequency:g}Hz")
        if self.driver is not None and self.driver.speed:
            # Worth shouting about: a velocity limit below what the gait
            # demands makes the robot jitter in place instead of walking,
            # and looks like a gait bug rather than a setting.
            print(f"  NOTE: servo speed limited to {self.driver.speed} "
                  f"(0 = unlimited). This SLOWS the joints and can make the "
                  f"gait stutter.")
        print("Ctrl+C to stop\n")

    def _maybe_report(self):
        now = time.monotonic()
        if now - self._last_report < 0.5:
            return
        self._last_report = now

        line = (f"[{self.tick:6d}] "
                f"{'stand' if self.gait.standing else 'sit  '} "
                f"h={self.gait.body_height_mm:5.1f}mm "
                f"stride={self.gait.stride_mm:+6.1f} "
                f"turn={self.gait.turn_mm:+6.1f}")
        if self.imu is not None:
            r, p, y = self.imu.rpy()
            line += f" | roll={r:+6.1f} pitch={p:+6.1f} yaw={y:+6.1f}"
        print(line)

    def _say(self, message):
        if self.verbose:
            print(f"  -> {message}")


def build_parser():
    p = argparse.ArgumentParser(
        description="Run the QBi gait controller at 50Hz.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--hardware", action="store_true",
                   help="drive the real servos (default is a dry run)")
    p.add_argument("--imu", action="store_true",
                   help="read the BNO085 (automatic with --hardware)")
    p.add_argument("--no-imu", action="store_true",
                   help="run without the IMU -- attitude telemetry only, "
                        "nothing in the safety monitor depends on it")
    p.add_argument("--no-safety", action="store_true",
                   help="disable the safety monitor entirely (not recommended)")
    p.add_argument("--retry-after", type=float, default=60.0, metavar="SEC",
                   help="seconds to stay relaxed after a fault (default 60)")
    p.add_argument("--max-retries", type=int, default=3,
                   help="give up after this many faults (default 3)")
    p.add_argument("--joystick", metavar="PATH", default=None,
                   help="force a specific /dev/input/eventN")
    p.add_argument("--no-joystick", action="store_true",
                   help="skip gamepad detection entirely")
    p.add_argument("--stride", type=float, default=0.0, metavar="X",
                   help="open-loop forward speed -1..1 (no gamepad needed)")
    p.add_argument("--turn", type=float, default=0.0, metavar="X",
                   help="open-loop turn rate -1..1 (no gamepad needed)")
    p.add_argument("--stand", action="store_true",
                   help="start standing instead of sitting")
    # Every default below comes from qbi_robot_parameters, not a literal --
    # these used to disagree with both the GaitEngine defaults and their own
    # help text (stance-x-offset defaulted to +27 while its help said -15).
    p.add_argument("--stand-height", type=float,
                   default=params.STAND_HEIGHT_MM, metavar="MM",
                   help=f"body height when standing "
                        f"(default {params.STAND_HEIGHT_MM:.0f}mm)")
    p.add_argument("--body-shift-y-mm", type=float,
                   default=params.BODY_SHIFT_Y_MM, metavar="MM",
                   help=f"how far the body leans sideways, away from "
                        f"whichever foot is lifting. This is what buys a "
                        f"stability margin -- a centred CoM sits exactly ON "
                        f"every support triangle boundary, so some motion is "
                        f"mandatory. 0 disables it "
                        f"(default {params.BODY_SHIFT_Y_MM:.0f}mm)")
    p.add_argument("--stance-x-offset-mm", type=float,
                   default=params.STANCE_X_OFFSET_MM, metavar="MM",
                   help=f"where each foot plants relative to its hip_aa axis "
                        f"(+forward). Negative puts them behind the hips so "
                        f"the support polygon centres on the CoM "
                        f"(default {params.STANCE_X_OFFSET_MM:+.0f}mm)")
    p.add_argument("--no-sync", action="store_true",
                   help="disable coordinated motion (each joint given its "
                        "own Goal_Velocity so they all finish together). On "
                        "by default; turn it off to A/B against the old "
                        "shared-velocity behaviour, which makes the foot bow "
                        "off its commanded path mid-swing")
    p.add_argument("--speed", type=int, default=None, metavar="N",
                   help="servo Goal_Velocity; 0 = unlimited (the default). "
                        "A positive value SLOWS the joints and will make a "
                        "trot stutter -- only for deliberate slow motion")
    p.add_argument("--ramp", type=float, default=0.0, metavar="SEC",
                   help="ease from the servos' measured pose into the gait "
                        "over this long at startup (default 1.5, 0 disables)")
    p.add_argument("--duration", type=float, default=None, metavar="SEC",
                   help="stop automatically after this long")
    p.add_argument("--port", default=params.SERIAL_PORT)
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv=None, input_handler=None):
    """Run the controller. `input_handler` swaps the gamepad for anything
    else exposing the same tiny surface (connected/axis/was_pressed/
    start/stop) -- that is how qbi_keyboard_teleop drives the identical
    gait -> IK -> bus path with no gamepad attached. Lifecycle is owned
    here either way: whatever handler we end up with gets start()ed now and
    stop()ped in the finally below."""
    args = build_parser().parse_args(argv)

    joystick = input_handler
    if joystick is None and not args.no_joystick:
        from .joystick_handler import JoystickHandler
        joystick = JoystickHandler(device_path=args.joystick,
                                   verbose=not args.quiet)
    if joystick is not None:
        joystick.start()

    # The IMU comes up with the servos so a hardware run always has attitude
    # on the status line. It is telemetry only -- the safety monitor does not
    # read it, so losing it costs visibility, not protection.
    want_imu = (args.imu or args.hardware) and not args.no_imu
    imu = None
    if want_imu:
        from qbi_hardware.imu.bno085 import BNO085
        imu = BNO085()
        if imu.available:
            imu.start()
        else:
            print("IMU unavailable -- continuing without attitude telemetry")
            imu = None

    driver = None
    if args.hardware:
        from qbi_hardware.servo_driver import ServoDriver
        driver = ServoDriver(
            port=args.port,
            speed=params.SERVO_SPEED if args.speed is None else args.speed,
            verbose=not args.quiet)
        try:
            driver.open()
        except Exception as exc:
            print(f"Could not open the servo bus on {args.port}: {exc}")
            print("Fix the connection, or drop --hardware for a dry run.")
            # Bailing out here still has to shut down whatever already
            # started, or the joystick and IMU threads outlive the failure.
            if joystick:
                joystick.stop()
            if imu:
                imu.stop()
            return 1

    # Safety supervision only means anything with real servos to protect.
    monitor = None
    if args.hardware and not args.no_safety:
        from qbi_monitor.safety import SafetyMonitor
        monitor = SafetyMonitor(driver=driver,
                                retry_after_s=args.retry_after,
                                max_retries=args.max_retries,
                                verbose=not args.quiet)
        if not monitor.start():
            print("Refusing to start -- see the fault above.")
            if joystick:
                joystick.stop()
            if imu:
                imu.stop()
            driver.close()
            return 2

    controller = RobotController(driver=driver, joystick=joystick, imu=imu,
                                 monitor=monitor,
                                 stand_height=args.stand_height,
                                 body_shift_y_mm=args.body_shift_y_mm,
                                 stance_x_offset_mm=args.stance_x_offset_mm,
                                 ramp_seconds=args.ramp,
                                 sync_moves=not args.no_sync,
                                 verbose=not args.quiet)
    controller.manual_stride = args.stride
    controller.manual_turn = args.turn
    if args.stand or args.stride or args.turn:
        controller.gait.set_stand(True)

    # SIGTERM should land the robot the same way Ctrl+C does.
    signal.signal(signal.SIGTERM, lambda *_: setattr(controller, "running", False))

    try:
        controller.run(duration=args.duration)
        controller.sit_and_stop()
    finally:
        if joystick:
            joystick.stop()
        if imu:
            imu.stop()
        if driver:
            # If a fault already killed torque, don't re-open the bus just to
            # relax again -- and never relax a robot that shut down cleanly
            # while standing without sitting it down first.
            driver.close(relax=not controller.relaxed)

    # Non-zero tells a wrapper script the run ended in a fault rather than
    # finishing normally.
    return 2 if controller.halted else 0


if __name__ == "__main__":
    sys.exit(main())
