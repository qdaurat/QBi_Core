#!/usr/bin/env python3
"""Drive the robot. This is the script you run to make QBi move.

    python3 -m qbi_behavior.qbi_controller_teleop              # dry run, no servos
    python3 -m qbi_behavior.qbi_controller_teleop --hardware   # actually move
    python3 -m qbi_behavior.qbi_controller_teleop --hardware --imu

Gamepad (optional -- without one, use --stride/--turn/--strafe for open loop):

    WALKING
      left stick  up/down     forward / backward
      left stick  left/right  strafe left / right
      right stick left/right  turn (yaw) left / right
      CROSS                   stand / sit toggle
      CIRCLE                  bark (one press, one bark)
      OPTIONS                 relax (torque off) and quit

    STATIC GESTURES -- hold L2. Walking is cut to zero while it is held;
    the feet stay planted and the CHASSIS moves instead.
      L2 + left stick  up/down     tilt forward / backward  (pitch, about y)
      L2 + left stick  left/right  tilt left / right        (roll, about x)
      L2 + right stick left/right  rotate left / right      (yaw, about z)

    Both right-stick verticals do nothing, by design.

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

# Largest elapsed time the gait may be advanced by in one tick. Three ticks'
# worth: enough that ordinary jitter passes through untouched, small enough
# that a stall costs lost ground rather than a foot jumping its whole arc in
# one command.
MAX_TICK_DT = 3.0 * CONTROL_DT


class RobotController:
    """Ties gamepad + gait engine + IK + servo bus into one 50Hz loop."""

    def __init__(self, driver=None, joystick=None, imu=None, monitor=None,
                 stand_height=params.STAND_HEIGHT_MM, body_shift_y_mm=None,
                 stance_x_offset_mm=None, ramp_seconds=1.5,
                 sync_moves=True, gait=None, march_in_place=None,
                 voice=None, servo_log=None, verbose=True):
        self.driver = driver          # None => dry run
        self.joystick = joystick      # None => no gamepad
        self.imu = imu                # None => no IMU
        self.monitor = monitor        # None => no safety supervision
        self.voice = voice            # None => CIRCLE just prints
        self.servo_log = servo_log    # None => no CSV (qbi_monitor.servo_log)
        self.verbose = verbose
        # Last 12 angles sent, so each logged sample carries what its joint
        # was told to do next to what it reports.
        self._last_command = None

        self.ik = QBiKinematics()
        gait_kwargs = {}
        if body_shift_y_mm is not None:
            gait_kwargs['body_shift_y_mm'] = body_shift_y_mm
        if stance_x_offset_mm is not None:
            gait_kwargs['stance_x_offset_mm'] = stance_x_offset_mm
        if gait is not None:
            gait_kwargs['gait'] = gait
        if march_in_place is not None:
            gait_kwargs['march_in_place'] = march_in_place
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
        self.manual_strafe = 0.0

        # True while L2 is held: sticks pose the body instead of walking.
        self.pose_mode = False

        # When the last bark started, so a mashed CIRCLE cannot fire barks
        # over the top of each other. Tracked here rather than leaning on
        # Voice's own cooldown, which is a blanket 3s across every sound and
        # far too long for a button the operator is pressing on purpose.
        self._last_bark = None

        self.running = False
        self.tick = 0
        self._last_report = 0.0

        # Loop health. The gait now advances on measured time, so a slow loop
        # no longer silently becomes slow motion -- but it still costs
        # resolution, and nothing said so before.
        self.late_ticks = 0
        self._tick_seconds = CONTROL_DT
        self._report_tick = 0

        # Bus read health, counted HERE rather than in the safety monitor so
        # it still works under --no-safety -- which is exactly the mode you
        # run in while the read path is broken and the numbers matter most.
        self.reads_ok = 0
        self.reads_failed = 0
        self._reads_by_servo = {}

        # Set when the safety monitor has torque off. While latched, the loop
        # keeps ticking (so the monitor can decide to retry) but sends nothing
        # to the bus.
        self.halted = False
        self.relaxed = False

        # Set while the button's runstop has the servos limp (see
        # qbi_runstop_daemon). Separate from `relaxed` on purpose: a fault
        # recovery must never cancel a runstop, nor the other way round.
        self.runstopped = False
        self._next_resume_try = 0.0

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

        if self.driver is not None:
            self._check_runstop()

        if self.driver is not None and self.runstopped:
            # Limp, but keep the telemetry flowing: reads pass the runstop
            # gate, and the monitor and status line stay truthful.
            if self.tick % params.SERVO_POLL_EVERY_N_TICKS == 0:
                for index, state in self.driver.poll_group():
                    self.on_servo_sample(index, state)
        elif self.driver is not None and not self.relaxed:
            # sync_time is a FRACTION of the tick so the joints arrive early
            # and hold, rather than racing the next command's deadline.
            self.driver.command(angles, sync_time=self._sync_time(dt))
            self._last_command = angles
            # Telemetry runs SLOWER than the commands. Position writes are
            # the gait and go out every tick; reads feed the safety monitor
            # and the CSV, and temperature does not move in 20ms. Each poll
            # sync-reads one chain (3 servos), round-robin, so every joint
            # comes round every len(SERVO_CHAINS) polls.
            if self.tick % params.SERVO_POLL_EVERY_N_TICKS == 0:
                for index, state in self.driver.poll_group():
                    self.on_servo_sample(index, state)

        if self.monitor is not None and not self._supervise():
            self.tick += 1
            return None

        self.tick += 1
        return angles

    def _sync_time(self, dt):
        """Seconds each joint is given to finish this tick's move, or None.

        A FRACTION of the tick so the joints arrive early and hold, rather
        than racing the next command's deadline. Returns None -- meaning "do
        not coordinate" -- both when --no-sync is set and when
        SYNC_MOVE_FRACTION is 0, so the off state is one value rather than
        two that the driver happens to treat alike.
        """
        if not self.sync_moves or dt <= 0:
            return None
        span = dt * params.SYNC_MOVE_FRACTION
        return span if span > 0 else None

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

    def _check_runstop(self):
        """Follow the button's runstop. The bus gate has already made the
        servos limp; this only stops the loop from commanding and brings
        torque back once the daemon allows it."""
        latched = getattr(self.driver, "runstopped", False)
        if latched and not self.runstopped:
            self.runstopped = True
            reason = getattr(self.driver, "runstop_reason", "")
            print(f"  !! RUNSTOP{': ' + reason if reason else ''} "
                  f"-- torque OFF")
        elif not latched and self.runstopped:
            self.runstopped = False      # gate gone (bus closed / bypassed)
            return
        if (self.runstopped and not self.relaxed and not self.halted
                and getattr(self.driver, "runstop_clear", False)
                and time.monotonic() >= self._next_resume_try):
            self._resume_after_runstop()

    def _resume_after_runstop(self):
        """Torque back on after a runstop, restoring the previous task.

        Unlike a fault resume, the stand/sit state is KEPT: the robot gets
        back up if it was standing. The locomotion command and body pose are
        zeroed so it does not stride off while getting up -- the pad or the
        behavior re-issues them on the next tick.
        """
        # One attempt a second at most, so a servo that will not answer does
        # not turn into a resume attempt every tick.
        self._next_resume_try = time.monotonic() + 1.0
        if not self.driver.resume_after_runstop(measured_first=True):
            print("  !! runstop released, but could not read every servo -- "
                  "staying limp")
            return
        self.gait.set_command(0.0, 0.0, 0.0)
        self.gait.set_body_pose(0.0, 0.0, 0.0)
        if not self.ramp_from_measured():
            self.driver.latch_runstop("resume ramp aborted")
            return
        self.runstopped = False
        print("  -> runstop released: torque back ON, resuming")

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
        self.gait.set_command(0.0, 0.0, 0.0)
        self.gait.set_body_pose(0.0, 0.0, 0.0)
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
        sync_time = self._sync_time(CONTROL_DT)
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
        ok, bad = self._reads_by_servo.get(index, (0, 0))
        if state is None:
            self.reads_failed += 1
            self._reads_by_servo[index] = (ok, bad + 1)
        else:
            self.reads_ok += 1
            self._reads_by_servo[index] = (ok + 1, bad)

        if self.monitor is not None:
            self.monitor.note_servo(index, state)

        if self.servo_log is not None:
            commanded = (None if self._last_command is None
                         else self._last_command[index])
            self.servo_log.write(index, state, tick=self.tick,
                                 commanded_deg=commanded)

    def _read_input(self):
        if self.joystick is None or not self.joystick.connected:
            self.gait.set_command(self.manual_stride, self.manual_turn,
                                  self.manual_strafe)
            return

        left_x = self.joystick.axis("left_x")
        left_y = self.joystick.axis("left_y")
        right_x = self.joystick.axis("right_x")

        # L2 is the POSE MODIFIER. Held, the sticks stop being a velocity
        # command and become an attitude command, and locomotion is forced to
        # zero: "static gesture" is the whole point, and a 12deg pitch on top
        # of a full-stride trot is a leg reaching past where it can go.
        if self.joystick.button("l2"):
            self._enter_pose_mode()
            self.gait.set_command(0.0, 0.0, 0.0)
            # STICK -> BODY AXIS, spelled out because every one of these is a
            # sign waiting to be got backwards. Sticks read +1 up and +1
            # right; the body axes are right-hand rule about REP-103's +x
            # forward / +y left / +z up.
            #   stick up    -> tilt FORWARD  = nose down = +pitch about +y
            #   stick left  -> tilt LEFT     = left side DOWN = -roll about +x
            #                  (+roll LIFTS the left side), and stick left is
            #                  already -1, so roll passes through unnegated
            #   stick left  -> rotate LEFT   = counter-clockwise = +yaw, and
            #                  stick left is -1, so this one IS negated
            self.gait.set_body_pose(roll=left_x, pitch=left_y, yaw=-right_x)
        else:
            self._leave_pose_mode()
            self.gait.set_body_pose(0.0, 0.0, 0.0)
            # stride +1 = forward, and stick up is already +1.
            # turn   +1 = right, and stick right is already +1 (set_command's
            #             documented odd one out -- it is a NEGATIVE yaw rate,
            #             kept that way because the vision behaviors steer
            #             through it).
            # strafe +1 = LEFT, following the +y-left frame, so the stick's
            #             +1-is-right has to be negated here.
            self.gait.set_command(stride=left_y, turn=right_x,
                                  strafe=-left_x)

        if self.joystick.was_pressed("cross"):
            standing = self.gait.toggle_stand()
            self._say("standing up" if standing else "sitting down")

        if self.joystick.was_pressed("circle"):
            self.bark()

        if self.joystick.was_pressed("options"):
            self._say("OPTIONS pressed -- stopping")
            self.running = False

    def _enter_pose_mode(self):
        if not self.pose_mode:
            self.pose_mode = True
            self._say("L2 held: sticks pose the body, walking held at zero")

    def _leave_pose_mode(self):
        if self.pose_mode:
            self.pose_mode = False
            self._say("L2 released: back to level")

    # -- bark ----------------------------------------------------------------

    def bark(self, now=None):
        """CIRCLE. One press, one bark. Returns True if audio actually started.

        Deliberately NOT a latch. Playback is fire-and-forget in a detached
        process, so the only thing standing between a mashed button and two
        barks playing over each other is params.BARK_MIN_GAP_S -- set just
        past the length of the sound, so a second press still lands but never
        overlaps the first.
        """
        now = time.monotonic() if now is None else now
        if (self._last_bark is not None
                and now - self._last_bark < params.BARK_MIN_GAP_S):
            return False
        self._last_bark = now
        if self.voice is None:
            print("  woof (no voice attached)")
            return False
        # force=True: the gap above is the one that governs, not Voice's
        # blanket 3s cooldown.
        return self.voice.bark(force=True)

    # -- the loop ----------------------------------------------------------

    def run(self, duration=None):
        """Run the control loop until Ctrl+C, OPTIONS, or `duration` seconds."""
        self._print_banner()

        # Before the loop's first command goes out: servos run unlimited, so
        # close whatever gap exists between where the robot actually is and
        # where the gait wants it, gradually. Not while the runstop is
        # engaged: step() ramps on its own once the daemon allows torque.
        if getattr(self.driver, "runstopped", False):
            print(f"  !! starting in RUNSTOP "
                  f"({getattr(self.driver, 'runstop_reason', '')}) -- "
                  f"torque comes on once it clears")
        else:
            self.ramp_from_measured()

        self.running = True
        started = time.monotonic()
        next_tick = started
        last_tick = None
        # Seed the report window here, not at construction: _last_report of
        # 0.0 makes the first span "seconds since boot" and prints LOOP 0Hz.
        self._last_report = started
        self._report_tick = self.tick

        try:
            while self.running:
                now = time.monotonic()
                if duration is not None and now - started >= duration:
                    break

                # Advance the gait by the time that ACTUALLY elapsed, not by
                # the nominal tick. This used to pass CONTROL_DT
                # unconditionally, which meant a loop running slow did not
                # drop motion -- it ran the whole gait in slow motion, and
                # WALK_FREQ silently stopped meaning what it said. Measured
                # on the PCB during bring-up: corrupt servo reads were each
                # blocking on the bus timeout, the loop fell to 20Hz, and the
                # robot walked at a third of the commanded speed. It looked
                # like a gait problem for a week.
                #
                # CLAMPED, because the other failure is worse: a one-off
                # stall (a scheduling hiccup, a slow bus retry) would
                # otherwise hand the gait a huge dt and jump every foot
                # across its arc in a single command -- at unlimited servo
                # speed, a real lurch. Past the clamp the robot loses time
                # rather than teleporting, which is the safe way to fall
                # behind.
                dt = CONTROL_DT if last_tick is None else now - last_tick
                dt = min(dt, MAX_TICK_DT)
                last_tick = now
                self._tick_seconds = dt

                self.step(dt=dt)

                # Fixed-rate scheduling against an absolute deadline, so a
                # slow tick doesn't permanently shift the whole cadence.
                next_tick += CONTROL_DT
                sleep_for = next_tick - time.monotonic()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                else:
                    # Fell behind; resync rather than spiral.
                    next_tick = time.monotonic()
                    self.late_ticks += 1

                if self.verbose:
                    self._maybe_report()
        except KeyboardInterrupt:
            print("\ninterrupted")
        finally:
            self.running = False
            if self.verbose:
                self._print_read_report()

    def _print_read_report(self):
        """Bus read reliability over the whole run, per servo.

        poll_group() refreshes one chain per poll round-robin, so over a run
        of any length every servo gets a comparable number of attempts. A single
        bad row is a connector or a cable; every row equally bad is the bus
        itself.
        """
        total = self.reads_ok + self.reads_failed
        if not total:
            return
        rate = self.reads_ok / total * 100.0
        print(f"\nBus reads: {self.reads_ok}/{total} ok ({rate:.1f}%)"
              f"   ticks {self.tick}, late {self.late_ticks}")
        if self.reads_failed and self._reads_by_servo:
            worst = sorted(self._reads_by_servo.items(),
                           key=lambda kv: kv[1][0] / max(1, sum(kv[1])))
            names = self.driver.joint_names if self.driver else params.JOINT_NAMES
            shown = [f"{names[i]} {ok}/{ok+bad}" for i, (ok, bad) in worst[:4]]
            print(f"  worst servos: {', '.join(shown)}")

    def sit_and_stop(self):
        """Lower the robot gently, then leave the servos holding a sane pose."""
        if (self.driver is None or self.relaxed or self.halted
                or self.runstopped):
            # Torque is already off (or deliberately killed by a fault) --
            # re-energising 12 servos just to sit down would undo exactly
            # what the safety monitor decided.
            return
        self._say("sitting down before shutdown")
        self.gait.set_command(0.0, 0.0, 0.0)
        self.gait.set_body_pose(0.0, 0.0, 0.0)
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
        # Report the amplitude ACTUALLY in use, not the one requested: the
        # comfort limits may have reduced it, and a shift that quietly
        # shrank is a stability margin quietly lost.
        amp = self.gait.body_shift_amplitude_mm
        print(f"  stance: feet {abs(offset):.0f}mm {where} the hip axis, "
              f"body sways +-{amp:.1f}mm sideways")
        if self.gait.body_shift_limited_by:
            peak_v, peak_a = self.gait.body_shift_peaks
            which = ("velocity" if self.gait.body_shift_limited_by == "vel"
                     else "acceleration")
            print(f"  NOTE: sway reduced from "
                  f"{self.gait.body_shift_y_mm:.1f}mm by the {which} limit "
                  f"({peak_v:.0f}mm/s, {peak_a/9810:.2f}g peak).\n"
                  f"        That is less stability margin. For the full "
                  f"amplitude AND the same\n        gentleness, give the "
                  f"move a longer all-down gap: raise WALK_DUTY\n"
                  f"        or lower WALK_FREQ.")
        angles = self.gait.turn_stroke_angles_deg
        print(f"  turning: feet sweep one {self.gait.turn_radius_mm:.0f}mm "
              f"circle, strokes at +-{abs(angles[0]):.0f}deg\n"
              f"           from fore/aft, up to "
              f"{self.gait.max_turn_deg:g}deg of yaw per cycle")
        if self.gait.march_in_place:
            print("  legs: MARCHING IN PLACE -- they cycle with nothing "
                  "commanded (a tuning aid)")
        if self.gait.gait == "trot":
            print(f"  gait: TROT -- diagonal pairs, only 2 feet down at any "
                  f"instant.\n        That is a LINE through the CoM, not a "
                  f"triangle: the robot is\n        always tipping and being "
                  f"caught. Hold it or use a stand.")
            print(f"  at {self.gait.frequency:g}Hz")
        else:
            print(f"  swing order: {' -> '.join(SWING_ORDER)} "
                  f"at {self.gait.frequency:g}Hz")
        self._warn_about_frequency()
        if self.joystick is not None and self.joystick.connected:
            print("  pad: L stick = walk + strafe | R stick X = turn | "
                  "CROSS = stand/sit\n"
                  "       CIRCLE = bark | OPTIONS = quit\n"
                  "       HOLD L2 = static gestures -- L stick tilts, "
                  "R stick X yaws\n"
                  f"       (tilt +-{self.gait.max_roll_deg:.0f}/"
                  f"{self.gait.max_pitch_deg:.0f}deg, yaw "
                  f"+-{self.gait.max_yaw_deg:.0f}deg; walking is held at "
                  f"zero while posing)")
        if self.driver is not None:
            every = params.SERVO_POLL_EVERY_N_TICKS
            per_servo = CONTROL_HZ / every / len(self.driver.servo_ids)
            print(f"  telemetry: 1 servo every {every} tick"
                  f"{'s' if every != 1 else ''} -> each joint refreshed "
                  f"{per_servo:.1f}x/s\n"
                  f"             (writes still go out every tick -- they are "
                  f"the gait)")
        if self.sync_moves and self._sync_time(CONTROL_DT) is None:
            # Easy to leave at 0 after an A/B and then wonder why the foot
            # bows again, because nothing else in the run says so.
            print("  NOTE: coordinated motion is OFF -- SYNC_MOVE_FRACTION "
                  "is 0, so every joint\n        shares one Goal_Velocity "
                  "and short-travel joints park early.")
        if self.driver is not None and self.driver.speed:
            # Worth shouting about: a velocity limit below what the gait
            # demands makes the robot jitter in place instead of walking,
            # and looks like a gait bug rather than a setting.
            print(f"  NOTE: servo speed limited to {self.driver.speed} "
                  f"(0 = unlimited). This SLOWS the joints and can make the "
                  f"gait stutter.")
        print("Ctrl+C to stop\n")

    def _warn_about_frequency(self):
        """Say when WALK_FREQ is asking for more than the robot can give.

        Two separate ceilings, and neither announces itself -- a gait that is
        too fast does not fail, it quietly stops tracking and looks like a
        mechanical fault.

        RESOLUTION: the swing is described by whole control ticks, so at
        50Hz a 3Hz trot gets about 8 points for the entire foot arc.
        ACCELERATION: the knee has to cover its sweep inside the swing, and
        the STS3215 delivers roughly 1086deg/s2 at Maximum_Acceleration=120.
        Demand goes as 1/T^2, so it grows much faster than the frequency.
        """
        swing = (1.0 - self.gait.duty) / self.gait.frequency
        ticks = swing * CONTROL_HZ
        if ticks < 12.0:
            print(f"  NOTE: at {self.gait.frequency:g}Hz the swing lasts "
                  f"{swing*1000:.0f}ms = {ticks:.0f} control ticks.\n"
                  f"        The whole foot arc is described by {ticks:.0f} "
                  f"points; below ~12 it is visibly faceted,\n"
                  f"        and the joints are being asked to accelerate as "
                  f"1/T^2. Measured ceiling on\n"
                  f"        these servos is about 1.5Hz -- past that the foot "
                  f"stops tracking its path.")

    def _maybe_report(self):
        now = time.monotonic()
        if now - self._last_report < 0.5:
            return
        # Real loop rate, from ticks actually completed per unit of wall
        # time. Worth printing: the tick counter in this very line was the
        # only evidence that the loop had dropped to 20Hz on the PCB, and it
        # took reading two log excerpts side by side to notice.
        span = now - self._last_report
        rate = (self.tick - self._report_tick) / span if span > 0 else 0.0
        self._report_tick = self.tick
        self._last_report = now

        line = (f"[{self.tick:6d}] "
                f"{'stand' if self.gait.standing else 'sit  '} "
                f"h={self.gait.body_height_mm:5.1f}mm "
                f"stride={self.gait.stride_mm:+6.1f} "
                f"turn={self.gait.turn_deg:+5.1f}d")
        # Flagged, not just reported: below ~90% of nominal the gait is
        # losing resolution and the bus is the usual reason.
        if rate < CONTROL_HZ * 0.9:
            line += f" | LOOP {rate:.0f}Hz (want {CONTROL_HZ:.0f})"
        if abs(self.gait.strafe_mm) > 0.05:
            line += f" strafe={self.gait.strafe_mm:+6.1f}"
        roll, pitch, yaw = self.gait.body_pose_deg
        if max(abs(roll), abs(pitch), abs(yaw)) > 0.05:
            line += (f" | POSE r={roll:+5.1f} p={pitch:+5.1f} y={yaw:+5.1f}")
        total = self.reads_ok + self.reads_failed
        if total and self.reads_failed:
            line += f" | reads {self.reads_ok/total*100:.0f}%"
        if self.relaxed:
            # The log kept printing stride and height while the robot lay
            # limp on the floor -- step() sends nothing while relaxed, so
            # those numbers were the gait talking to itself.
            line += " | RELAXED (not commanding)"
        if self.runstopped:
            line += " | RUNSTOP (button)"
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
    p.add_argument("--no-runstop", action="store_true",
                   help="drive the servos WITHOUT the button runstop daemon "
                        "(bench only; same as QBI_NO_RUNSTOP=1)")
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
                   help=f"open-loop turn rate -1..1, + is RIGHT. Full stick "
                        f"is {params.MAX_TURN_DEG:g}deg of body yaw per step "
                        f"cycle (no gamepad needed)")
    p.add_argument("--strafe", type=float, default=0.0, metavar="X",
                   help="open-loop sideways speed -1..1, + is LEFT "
                        "(no gamepad needed)")
    p.add_argument("--no-voice", action="store_true",
                   help="skip the speaker entirely -- CIRCLE then just prints")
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
    p.add_argument("--gait", default=params.GAIT, choices=("walk", "trot"),
                   help=f"walk = 4-beat crawl, three feet always down, "
                        f"statically stable. trot = diagonal pairs, only TWO "
                        f"feet down, which is a LINE not a triangle -- it "
                        f"will rock. Default {params.GAIT}")
    p.add_argument("--march-in-place", dest="march_in_place",
                   action="store_true", default=params.MARCH_IN_PLACE,
                   help="keep the legs cycling while standing with nothing "
                        "commanded. A TUNING aid -- it gives a repeatable "
                        "foot lift to watch with the robot going nowhere. "
                        f"Default {params.MARCH_IN_PLACE}; "
                        "qbi_keyboard_teleop turns it on")
    p.add_argument("--no-march-in-place", dest="march_in_place",
                   action="store_false",
                   help="stand still when nothing is commanded (the default)")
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
    p.add_argument("--servo-log", metavar="PATH", default=None,
                   help="write every servo telemetry sample to this CSV "
                        "(commanded vs measured angle, load, temperature, "
                        "faults, failed reads); with --hardware only")
    p.add_argument("--quiet", action="store_true")
    return p


def main(argv=None, input_handler=None, defaults=None):
    """Run the controller.

    `input_handler` swaps the gamepad for anything else exposing the same
    tiny surface (connected/axis/button/was_pressed/start/stop) -- that is
    how qbi_keyboard_teleop drives the identical gait -> IK -> bus path with
    no gamepad attached. Lifecycle is owned here either way: whatever handler
    we end up with gets start()ed now and stop()ped in the finally below.

    `defaults` overrides argparse defaults before parsing, so a wrapper
    script can change what a flag defaults to WITHOUT losing the ability to
    override it on the command line -- which is what injecting a literal
    "--march-in-place" into argv would have cost.
    """
    parser = build_parser()
    if defaults:
        parser.set_defaults(**defaults)
    args = parser.parse_args(argv)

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
            verbose=not args.quiet,
            runstop=not args.no_runstop)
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

    # ONE Voice for the whole process, handed to both the safety monitor and
    # the controller. Two of them would each hold their own cooldown state
    # and race for the same ALSA device. Built even in a dry run, so CIRCLE
    # can be tested without energising 12 servos -- it only reads
    # /proc/asound/cards, it does not open anything.
    voice = None
    if not args.no_voice:
        from qbi_monitor.voice import Voice
        voice = Voice(verbose=not args.quiet)

    # Safety supervision only means anything with real servos to protect.
    monitor = None
    if args.hardware and not args.no_safety:
        from qbi_monitor.safety import SafetyMonitor
        monitor = SafetyMonitor(driver=driver,
                                voice=voice,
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

    servo_log = None
    if args.servo_log:
        if driver is None:
            print("--servo-log needs --hardware (a dry run reads no servos); "
                  "ignoring it")
        else:
            from qbi_monitor.servo_log import ServoLog
            servo_log = ServoLog(args.servo_log, driver.joint_names,
                                 driver.servo_ids,
                                 to_degrees=driver.steps_to_degrees)
            print(f"Servo telemetry -> {args.servo_log}")

    controller = RobotController(driver=driver, joystick=joystick, imu=imu,
                                 monitor=monitor, servo_log=servo_log,
                                 stand_height=args.stand_height,
                                 body_shift_y_mm=args.body_shift_y_mm,
                                 stance_x_offset_mm=args.stance_x_offset_mm,
                                 ramp_seconds=args.ramp,
                                 sync_moves=not args.no_sync,
                                 gait=args.gait,
                                 march_in_place=args.march_in_place,
                                 voice=voice,
                                 verbose=not args.quiet)
    controller.manual_stride = args.stride
    controller.manual_turn = args.turn
    controller.manual_strafe = args.strafe
    if args.stand or args.stride or args.turn or args.strafe:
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
        if servo_log:
            servo_log.close()
            print(f"Servo telemetry: {servo_log.rows} rows in {servo_log.path}")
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
