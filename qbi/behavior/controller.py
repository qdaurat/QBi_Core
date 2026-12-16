"""RobotController: the 50 Hz loop of input -> gait engine -> IK -> servo bus.

Every app that moves the robot drives one of these. Input comes from a `pad`
object shaped like a gamepad (see PAD_AXES / PAD_BUTTONS); the keyboard app
(`qbi.demos.walk_keyboard.KeyboardHandler`) is the one in use. Without a pad,
or with one that is not connected, the loop walks on `manual_stride`,
`manual_turn` and `manual_strafe`, which is how the person-following
behaviors steer.

Pad mapping:

    WALKING
      left stick  up/down     forward / backward
      left stick  left/right  strafe left / right
      right stick left/right  turn left / right
      cross                   stand / sit toggle
      circle                  bark (one press, one bark)
      options                 stop the loop

    STATIC GESTURES -- hold l2. Walking is held at zero and the chassis
    tilts/rotates over planted feet instead.
      l2 + left stick  up/down     tilt forward / backward  (pitch)
      l2 + left stick  left/right  tilt left / right        (roll)
      l2 + right stick left/right  rotate left / right      (yaw)
"""

import math
import time

from qbi import params
from qbi.hardware.gait import GaitEngine
from qbi.params import SWING_ORDER
from qbi.hardware.ik import QBiKinematics
from qbi.params import CONTROL_HZ, CONTROL_DT

# The input contract: the only axes and buttons _read_input() reads. Sticks
# read -1..1 with +1 up / right.
PAD_AXES = ("left_x", "left_y", "right_x")
PAD_BUTTONS = ("l2", "cross", "circle", "options")

# Largest move any joint may make in one command of the startup ramp. Servos
# run at unlimited speed, so a commanded step is executed at full speed;
# keeping each step small is what makes that safe.
MAX_RAMP_STEP_DEG = 2.0

# Largest elapsed time one tick may advance the gait by. Ordinary jitter
# passes through; a stall costs lost ground instead of a foot jumping its
# whole arc in one command.
MAX_TICK_DT = 3.0 * CONTROL_DT


class RobotController:
    """Ties a pad, the gait engine, IK and the servo bus into one 50 Hz loop."""

    def __init__(self, driver=None, pad=None, monitor=None,
                 stand_height=params.STAND_HEIGHT_MM, body_shift_y_mm=None,
                 stance_x_offset_mm=None, ramp_seconds=1.5,
                 sync_moves=True, gait=None, march_in_place=None,
                 voice=None, servo_log=None, verbose=True):
        self.driver = driver          # None => dry run
        self.pad = pad                # None => manual_* commands only
        self.monitor = monitor        # None => no safety supervision
        self.voice = voice            # None => a bark just prints
        self.servo_log = servo_log    # None => no CSV (qbi.monitor.servo_log)
        self.verbose = verbose
        # Last 12 angles sent, so each logged sample carries its command.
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
        # Seconds to ease from the measured pose to the gait's first pose.
        self.ramp_seconds = ramp_seconds

        # Coordinated motion: each tick every joint gets its own
        # Goal_Velocity so they all finish together. One shared rate lets a
        # short-travel joint park early, which bows the foot path (see
        # params.SYNC_MOVE_FRACTION).
        self.sync_moves = sync_moves

        # Open-loop command, used whenever no pad is connected.
        self.manual_stride = 0.0
        self.manual_turn = 0.0
        self.manual_strafe = 0.0

        # True while l2 is held: the sticks pose the body instead of walking.
        self.pose_mode = False

        # Start of the last bark; see bark().
        self._last_bark = None

        self.running = False
        self.tick = 0
        self._last_report = 0.0

        # Loop health: ticks that missed their deadline.
        self.late_ticks = 0
        self._tick_seconds = CONTROL_DT
        self._report_tick = 0

        # Bus read health, counted here rather than in the safety monitor so
        # it still works with the monitor off.
        self.reads_ok = 0
        self.reads_failed = 0
        self._reads_by_servo = {}

        # Set while the safety monitor has torque off. The loop keeps ticking
        # (so the monitor can decide to retry) but sends nothing to the bus.
        self.halted = False
        self.relaxed = False

        # Set while the button's runstop has the servos limp (qbi.runstop).
        # Separate from `relaxed`: a fault recovery must never cancel a
        # runstop, nor the other way round.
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
        """Advance one control tick. Returns the 12 joint angles commanded,
        or None while the safety monitor has torque off."""
        self._read_input()

        foot_targets = self.gait.update(dt=dt)
        angles = self.joint_angles(foot_targets)

        if self.driver is not None:
            self._check_runstop()

        if self.driver is not None and self.runstopped:
            # Limp, but reads pass the runstop gate, so telemetry continues.
            if self.tick % params.SERVO_POLL_EVERY_N_TICKS == 0:
                for index, state in self.driver.poll_group():
                    self.on_servo_sample(index, state)
        elif self.driver is not None and not self.relaxed:
            self.driver.command(angles, sync_time=self._sync_time(dt))
            self._last_command = angles
            # Writes go out every tick (they ARE the gait); reads only feed
            # the monitor and the CSV, so they run slower: one chain
            # (3 servos) per poll, round-robin.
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

        A fraction of the tick, so the joints arrive early and hold rather
        than race the next command. None (not 0.0) whenever coordination is
        off, so "off" is one recognisable value.
        """
        if not self.sync_moves or dt <= 0:
            return None
        span = dt * params.SYNC_MOVE_FRACTION
        return span if span > 0 else None

    def _supervise(self):
        """Run the safety monitor. Returns False while torque is off."""
        from qbi.monitor.safety import Action

        verdict = self.monitor.update()

        if verdict.action is Action.CONTINUE:
            if verdict.resume and self.relaxed:
                self._resume_after_fault()
            return not self.relaxed

        if not self.relaxed:
            # Any fault: torque off immediately, no crouch.
            self._relax_now(verdict.reason)

        if verdict.action is Action.HALT:
            self.halted = True
            self.running = False
        return False

    def _check_runstop(self):
        """Follow the button's runstop. The bus gate has already made the
        servos limp; this stops the loop commanding and brings torque back
        once the daemon allows it."""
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

        Unlike a fault resume, stand/sit is KEPT. The walk command and body
        pose are zeroed so it does not stride off while getting up; the pad
        or behavior re-issues them next tick.
        """
        # At most one attempt a second, so a silent servo is not retried
        # every tick.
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
        """Re-enable torque at the servos' MEASURED positions, not the stale
        goal, so nothing snaps; then sit, since a fault means the footing is
        not trusted."""
        self.relaxed = False
        if self.driver is None:
            return

        current = self.driver.measured_degrees()
        if current is not None:
            self.driver.command(current)

        self.gait.set_stand(False)
        self.gait.set_command(0.0, 0.0, 0.0)
        self.gait.set_body_pose(0.0, 0.0, 0.0)
        print("  -> torque back ON, resuming from measured positions")

    def ramp_from_measured(self, seconds=None):
        """Ease from where the servos ARE to the gait's first pose.

        Servos run unlimited (Goal_Velocity 0) so the gait can track a trot,
        which means one command across a large angle executes at full speed.
        That matters for the first command after torque comes on, so read
        the measured angles and step to the target over `seconds`, each step
        small.

        Returns False (and commands nothing) if any servo fails to report:
        ramping toward a half-known pose is worse than not ramping. No-op in
        a dry run.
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

        # Whichever is stricter: the duration, or the per-command joint cap.
        # A short ramp across a wide gap would otherwise take large steps.
        steps = max(1,
                    int(seconds * CONTROL_HZ),
                    math.ceil(biggest / MAX_RAMP_STEP_DEG))
        self._say(f"ramping to the start pose over {steps * CONTROL_DT:.1f}s "
                  f"({steps} steps, largest joint move {biggest:.0f}deg)")

        # Coordinated moves measure travel from the previous command; seed
        # it so the ramp itself is coordinated too.
        self.driver.sync_baseline()

        # Step 0 is exactly the measured pose: torque engages where the robot
        # already is before anything moves.
        sync_time = self._sync_time(CONTROL_DT)
        for step in range(steps + 1):
            blend = step / steps
            self.driver.command([s + (t - s) * blend
                                 for s, t in zip(start, target)],
                                sync_time=sync_time)
            time.sleep(CONTROL_DT)
        return True

    def on_servo_sample(self, index, state):
        """One servo's telemetry (state None = no reply).

        Overrides must call super(), or the safety monitor stops being fed
        and overheat, fault-flag and dropout detection silently stop.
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
        """Turn the pad's sticks into gait commands. Every stick -> body sign
        conversion lives here, and the tests pin each one."""
        if self.pad is None or not self.pad.connected:
            self.gait.set_command(self.manual_stride, self.manual_turn,
                                  self.manual_strafe)
            return

        left_x = self.pad.axis("left_x")
        left_y = self.pad.axis("left_y")
        right_x = self.pad.axis("right_x")

        # l2 = pose modifier. Locomotion is forced to zero: the pose envelope
        # is sized assuming no stride.
        if self.pad.button("l2"):
            self._enter_pose_mode()
            self.gait.set_command(0.0, 0.0, 0.0)
            # Body axes are right-hand rule about +x forward / +y left / +z up.
            #   stick up   (+1) -> nose down    = +pitch
            #   stick left (-1) -> left side down = -roll  (passes through)
            #   stick left (-1) -> rotate left  = +yaw     (negated)
            self.gait.set_body_pose(roll=left_x, pitch=left_y, yaw=-right_x)
        else:
            self._leave_pose_mode()
            self.gait.set_body_pose(0.0, 0.0, 0.0)
            # stride +1 = forward, turn +1 = RIGHT (set_command's convention),
            # strafe +1 = LEFT, so the stick's +1-is-right is negated.
            self.gait.set_command(stride=left_y, turn=right_x,
                                  strafe=-left_x)

        if self.pad.was_pressed("cross"):
            standing = self.gait.toggle_stand()
            self._say("standing up" if standing else "sitting down")

        if self.pad.was_pressed("circle"):
            self.bark()

        if self.pad.was_pressed("options"):
            self._say("quit pressed -- stopping")
            self.running = False

    def _enter_pose_mode(self):
        if not self.pose_mode:
            self.pose_mode = True
            self._say("posing the body, walking held at zero")

    def _leave_pose_mode(self):
        if self.pose_mode:
            self.pose_mode = False
            self._say("pose released: back to level")

    # -- bark ----------------------------------------------------------------

    def bark(self, now=None):
        """One press, one bark. Returns True if audio actually started.

        Playback is fire-and-forget, so params.BARK_MIN_GAP_S (just longer
        than the sound) is what stops a mashed key overlapping two barks.
        Voice's own blanket cooldown is bypassed with force=True.
        """
        now = time.monotonic() if now is None else now
        if (self._last_bark is not None
                and now - self._last_bark < params.BARK_MIN_GAP_S):
            return False
        self._last_bark = now
        if self.voice is None:
            print("  woof (no voice attached)")
            return False
        return self.voice.bark(force=True)

    # -- the loop ----------------------------------------------------------

    def run(self, duration=None):
        """Run the loop until Ctrl+C, the quit button, or `duration` seconds."""
        self._print_banner()

        # Ramp before the first loop command, unless the runstop is engaged:
        # step() ramps by itself once the daemon allows torque.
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
        self._last_report = started
        self._report_tick = self.tick

        try:
            while self.running:
                now = time.monotonic()
                if duration is not None and now - started >= duration:
                    break

                # Advance the gait by the time that actually elapsed, so a
                # slow loop drops resolution rather than running the gait in
                # slow motion. Clamped, so one stall cannot jump every foot
                # across its arc at unlimited servo speed.
                dt = CONTROL_DT if last_tick is None else now - last_tick
                dt = min(dt, MAX_TICK_DT)
                last_tick = now
                self._tick_seconds = dt

                self.step(dt=dt)

                # Absolute deadlines, so one slow tick does not shift the
                # cadence for good.
                next_tick += CONTROL_DT
                sleep_for = next_tick - time.monotonic()
                if sleep_for > 0:
                    time.sleep(sleep_for)
                else:
                    next_tick = time.monotonic()    # fell behind: resync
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
        """Bus read reliability over the run, worst servos first. One bad
        servo is a connector or cable; all equally bad is the bus."""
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
        """Lower the robot gently, leaving the servos holding the sit pose."""
        if (self.driver is None or self.relaxed or self.halted
                or self.runstopped):
            # Torque is already off; re-energising to sit would undo the
            # safety monitor's (or the runstop's) decision.
            return
        self._say("sitting down before shutdown")
        self.gait.set_command(0.0, 0.0, 0.0)
        self.gait.set_body_pose(0.0, 0.0, 0.0)
        self.gait.set_stand(False)
        # ~1.5s is enough for the height blend to converge.
        for _ in range(int(1.5 * CONTROL_HZ)):
            foot_targets = self.gait.update(dt=CONTROL_DT)
            self.driver.command(self.joint_angles(foot_targets))
            time.sleep(CONTROL_DT)

    # -- output ------------------------------------------------------------

    def _print_banner(self):
        mode = "HARDWARE" if self.driver else "DRY RUN (no servos)"
        pad = "input" if (self.pad and self.pad.connected) else "no input"
        print(f"\nQBi controller: {mode} | {pad} | "
              f"{CONTROL_HZ:.0f}Hz | {self.gait.gait}")
        offset = self.gait.stance_x_offset_mm
        where = "behind" if offset < 0 else "ahead of"
        # The amplitude in use, which the comfort limits may have reduced.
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
            print("  gait: TROT -- diagonal pairs, only 2 feet down at any "
                  "instant.\n        That is a LINE through the CoM, not a "
                  "triangle: the robot is\n        always tipping and being "
                  "caught. Hold it or use a stand.")
            print(f"  at {self.gait.frequency:g}Hz")
        else:
            print(f"  swing order: {' -> '.join(SWING_ORDER)} "
                  f"at {self.gait.frequency:g}Hz")
        self._warn_about_frequency()
        if self.pad is not None and self.pad.connected:
            print(f"  gestures: tilt +-{self.gait.max_roll_deg:.0f}/"
                  f"{self.gait.max_pitch_deg:.0f}deg, yaw "
                  f"+-{self.gait.max_yaw_deg:.0f}deg; walking is held at "
                  f"zero while posing")
        if self.driver is not None:
            every = params.SERVO_POLL_EVERY_N_TICKS
            per_servo = CONTROL_HZ / every / len(self.driver.servo_ids)
            print(f"  telemetry: 1 servo every {every} tick"
                  f"{'s' if every != 1 else ''} -> each joint refreshed "
                  f"{per_servo:.1f}x/s\n"
                  f"             (writes still go out every tick -- they are "
                  f"the gait)")
        if self.sync_moves and self._sync_time(CONTROL_DT) is None:
            # Otherwise nothing in the run says coordination is off.
            print("  NOTE: coordinated motion is OFF -- SYNC_MOVE_FRACTION "
                  "is 0, so every joint\n        shares one Goal_Velocity "
                  "and short-travel joints park early.")
        if self.driver is not None and self.driver.speed:
            # A velocity limit below what the gait demands makes the robot
            # jitter in place, which looks like a gait bug.
            print(f"  NOTE: servo speed limited to {self.driver.speed} "
                  f"(0 = unlimited). This SLOWS the joints and can make the "
                  f"gait stutter.")
        print("Ctrl+C to stop\n")

    def _warn_about_frequency(self):
        """Warn when the gait frequency exceeds what the robot can track.

        A too-fast gait does not fail, it stops tracking and looks like a
        mechanical fault. Two ceilings: resolution (the swing is drawn in
        whole ticks) and acceleration (the STS3215 gives ~1086 deg/s^2 at
        Maximum_Acceleration 120, and demand grows as 1/T^2).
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
        # Real loop rate, from ticks completed per wall-clock second.
        span = now - self._last_report
        rate = (self.tick - self._report_tick) / span if span > 0 else 0.0
        self._report_tick = self.tick
        self._last_report = now

        line = (f"[{self.tick:6d}] "
                f"{'stand' if self.gait.standing else 'sit  '} "
                f"h={self.gait.body_height_mm:5.1f}mm "
                f"stride={self.gait.stride_mm:+6.1f} "
                f"turn={self.gait.turn_deg:+5.1f}d")
        # Below ~90% of nominal the gait loses resolution; the bus is the
        # usual reason.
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
            # step() sends nothing while relaxed; the gait numbers above are
            # not reaching the robot.
            line += " | RELAXED (not commanding)"
        if self.runstopped:
            line += " | RUNSTOP (button)"
        print(line)

    def _say(self, message):
        if self.verbose:
            print(f"  -> {message}")
