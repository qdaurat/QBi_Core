"""Backend of the leg poser (qbi_leg_poser.py): plan a leg pose, check it,
then execute it. No HTTP, no browser -- the page only draws what this
returns, so every number on screen comes from here and is testable.

A plan is made either from JOINT angles (always) or from a FOOT position
(only in foot mode, which needs the IK zeros to be right -- see
foot_mode()). Either way the answer is the same shape: the three joint
angles, the leg's points to draw, and a list of problems. Execute refuses
any plan with a problem.

Limits, live readings, which joints are powered and the raw step writes all
come from qbi_hq.qbi_jog_joint.JogSession, so the poser and the jog screen
cannot disagree about where a joint may go.
"""

import json
import math
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import qbi_robot_parameters as params
from qbi_hardware.ik_solver import QBiKinematics
from qbi_hq.qbi_jog_joint import JogSession, to_logical, to_steps

L1, L2, L3 = params.HIP_LINK_MM, params.THIGH_MM, params.SHIN_MM
JOINTS = params.JOINT_TYPES                       # hip_aa, hip_fe, knee
MOVE_HZ = 50.0
MOVE_EPS_DEG = 0.5        # a planned joint closer than this to where it is does not move
SETTLE_S = 0.3
OFF_WARN_DEG = 3.0
POLL_S = 0.2

# Foot mode needs zero at the IK's zero: knee 0 = straight (it only folds
# forward, so its upper stop sits near 0) and hip_fe 0 = thigh straight
# down (it swings ~90 back from there). A record that misses these was
# zeroed somewhere else -- typically halfway between the stops.
KNEE_UPPER_STOP_MAX_DEG = 15.0
HIP_FE_UPPER_STOP_MIN_DEG = 60.0


def outboard(leg):
    return -1.0 if leg in (1, 3) else 1.0


def leg_points(leg, angles):
    """Forward kinematics in the IK's hip frame (mm, x fwd, y left, z up).
    Returns hip, end of the hip link, knee and foot -- the inverse of
    QBiKinematics.solve_leg_ik, pinned by test_leg_poser."""
    t1, t2, t3 = (math.radians(a) for a in angles)
    c1, s1 = math.cos(t1), math.sin(t1)

    def place(x, z_plane):
        y0 = outboard(leg) * L1                  # rotate (y0, z_plane) about +x by t1
        return (x, y0 * c1 - z_plane * s1, y0 * s1 + z_plane * c1)

    off = params.HIP_FE_X_OFFSET_MM[leg]          # hip_fe pivot, fore/aft of hip_aa
    knee = (off - L2 * math.sin(t2), -L2 * math.cos(t2))
    foot = (knee[0] - L3 * math.sin(t2 + t3), knee[1] - L3 * math.cos(t2 + t3))
    return {"hip": (0.0, 0.0, 0.0), "link": place(off, 0.0),
            "knee": place(*knee), "foot": place(*foot)}


def presets(leg):
    """Named foot positions (hip frame) for foot mode."""
    o = outboard(leg)
    straight = L2 + L3
    return {
        "Straight down": (params.HIP_FE_X_OFFSET_MM[leg], o * L1, -straight),
        "Stand": (params.STANCE_X_OFFSET_MM, o * params.STANCE_WIDTH_MM,
                  -params.STAND_HEIGHT_MM),
        "Crouch": (params.STANCE_X_OFFSET_MM, o * params.STANCE_WIDTH_MM,
                   -params.SIT_HEIGHT_MM),
        "Foot forward": (70.0, o * L1, -140.0),
        "Foot back": (-70.0, o * L1, -140.0),
        "Tuck": (0.0, o * L1, -90.0),
    }


class SimDriver:
    """Stands in for ServoDriver without --hardware: every servo answers and
    lands exactly where it is sent. Joints start at their zero, or inside
    their range when 0 is outside it."""

    def __init__(self, limits):
        start = []
        for i, lim in enumerate(limits):
            a = min(max(0.0, lim["lo"]), lim["hi"])
            start.append(to_steps(i, a))
        self.bus = SimpleNamespace(
            pos=dict(zip(params.SERVO_IDS, start)),
            read_states=lambda ids: [SimpleNamespace(position=self.bus.pos[s]) for s in ids],
            sync_write_positions=self._write,
            sync_write_torque=lambda sid, on: None)
        self.runstopped = False
        self.runstop_clear = True

    def _write(self, ids, steps, speed=0):
        self.bus.pos.update(zip(ids, steps))

    def resume_after_runstop(self, measured_first=True):
        self.runstopped = False
        return True

    def latch_runstop(self, why):
        self.runstopped = True


class PoseSession:
    def __init__(self, driver, limits, legs, poses_file, hardware,
                 sleep=time.sleep):
        self.jog = JogSession(driver, limits, legs, sleep=sleep)
        self.driver = driver
        self.limits = limits
        self.poses_file = Path(poses_file)
        self.hardware = hardware
        self.sleep = sleep
        self.ik = QBiKinematics()
        self.lock = threading.RLock()        # one bus user at a time
        self.busy = False
        self.relaxed = False
        self.last = None                     # last execute's result
        self._stop = threading.Event()
        self._poller = None

    # -- live reading --------------------------------------------------------

    def start_polling(self):
        def run():
            while not self._stop.is_set():
                if not self.busy:
                    with self.lock:
                        try:
                            self.jog.refresh()
                            if self.relaxed:  # moved by hand: follow it
                                for i in self.jog.active:
                                    if self.jog.read_steps[i] is not None:
                                        self.jog.steps[i] = self.jog.read_steps[i]
                        except Exception:     # noqa: BLE001 - keep the page alive
                            pass
                self._stop.wait(POLL_S)
        self._poller = threading.Thread(target=run, daemon=True)
        self._poller.start()

    def stop(self):
        self._stop.set()

    # -- checks --------------------------------------------------------------

    def leg_active(self, leg):
        return all(leg * 3 + j in self.jog.active for j in range(3))

    def foot_mode(self, leg):
        """(ok, reasons): can this leg be posed by its foot?"""
        reasons = []
        knee = self.limits[leg * 3 + 2]["stops"]
        hip_fe = self.limits[leg * 3 + 1]["stops"]
        if knee is None or hip_fe is None:
            reasons.append("no calibration record for hip_fe / knee")
        else:
            if knee[1] > params.KNEE_STRAIGHT_DEG + KNEE_UPPER_STOP_MAX_DEG:
                reasons.append(f"knee opens to {knee[1]:.0f} deg, past its straight-leg "
                               f"{params.KNEE_STRAIGHT_DEG:.0f} -- its "
                               "zero is not the straight leg (halfway?)")
            if hip_fe[1] < HIP_FE_UPPER_STOP_MIN_DEG:
                reasons.append(f"hip_fe only swings {hip_fe[1]:.0f} deg back from "
                               "'straight down' -- its zero is not the vertical thigh")
        return (not reasons, reasons)

    def moving(self, leg, angles):
        """Indices of this leg's joints the plan would actually move."""
        out = []
        for j, a in enumerate(angles):
            i = leg * 3 + j
            here = self.jog.target(i)
            if here is None or abs(a - here) > MOVE_EPS_DEG:
                out.append(i)
        return out

    def check(self, leg, angles):
        """Everything that stops this plan from being executed right now:
        a target out of range, or a joint that would move but cannot (past
        the servo rollover, beyond its stops, not powered). A joint the plan
        leaves where it is never blocks."""
        problems = []
        for i in self.moving(leg, angles):
            a = angles[i - leg * 3]
            lim = self.limits[i]
            name = params.JOINT_NAMES[i]
            movable, note = self.jog.joint_state(i)
            if not movable:
                problems.append(f"{name}: {note}")
            elif not self.jog.goal_allowed(i, a):
                problems.append(f"{name} {a:.1f} is outside {lim['lo']:.1f} .. {lim['hi']:.1f}")
        return problems

    # -- planning ------------------------------------------------------------

    def plan_from_joints(self, leg, angles):
        angles = [float(a) for a in angles]
        return self._answer(leg, angles, self.check(leg, angles))

    def plan_from_foot(self, leg, foot):
        ok, reasons = self.foot_mode(leg)
        if not ok:
            return {"error": "foot mode is off for this leg: " + "; ".join(reasons)}
        angles = self.ik.solve_leg_ik(*[float(v) for v in foot], leg)
        problems = self.check(leg, angles)
        reached = leg_points(leg, angles)["foot"]
        if math.dist(reached, foot) > 2.0:
            problems.append("the foot cannot reach there (nearest reachable shown)")
        return self._answer(leg, angles, problems)

    def _answer(self, leg, angles, problems):
        return {"leg": leg, "joints": [round(a, 2) for a in angles],
                "points": leg_points(leg, angles), "problems": problems}

    # -- moving --------------------------------------------------------------

    def execute(self, leg, angles, seconds):
        """Move this leg's three joints together, all arriving at once."""
        return self.execute_many({leg: angles}, seconds)

    def check_many(self, plans):
        """Problems with a several-leg plan, each naming its joint."""
        problems = []
        for leg, angles in plans.items():
            if not self.leg_active(leg):
                problems.append(f"{params.LEG_NAMES[leg]} is not powered "
                                "(no reply, or not in --legs)")
            else:
                problems += self.check(leg, angles)
        return problems

    def execute_many(self, plans, seconds):
        """Move every joint of every planned leg together: one eased move,
        all joints arriving at once. Nothing moves unless every leg's plan
        passes. plans = {leg index: [hip_aa, hip_fe, knee]}."""
        plans = {int(leg): [float(a) for a in angles] for leg, angles in plans.items()}
        seconds = max(0.3, min(float(seconds), 10.0))
        if not plans:
            return {"ok": False, "message": "no leg planned"}
        problems = self.check_many(plans)
        if problems:
            return {"ok": False, "message": "refused: " + "; ".join(problems)}
        if self.driver.runstopped:
            return {"ok": False, "message": "RUNSTOP is on -- release it, then Resume"}
        with self.lock:
            if self.busy:
                return {"ok": False, "message": "already moving"}
            self.busy = True
        try:
            with self.lock:
                if self.relaxed:              # torque was off: start from where it lies
                    states = self.jog.driver.bus.read_states(
                        [self.jog.ids[i] for i in self.jog.active])
                    if any(s is None for s in states):
                        return {"ok": False, "message": "a servo did not answer -- not moving"}
                    for i, s in zip(self.jog.active, states):
                        self.jog.steps[i] = s.position
                    self.relaxed = False
            problems = self.check_many(plans)     # again: the joints may have moved
            if problems:
                return {"ok": False, "message": "refused: " + "; ".join(problems)}
            goal_by = {}
            for leg, angles in plans.items():
                for i in self.moving(leg, angles):
                    goal_by[i] = angles[i - leg * 3]
            idx = sorted(goal_by)
            if not idx:
                return {"ok": False, "message": "nothing to move"}
            start = [self.jog.target(i) for i in idx]
            goal = [goal_by[i] for i in idx]
            n = max(1, int(seconds * MOVE_HZ))
            for k in range(1, n + 1):
                if self.driver.runstopped:
                    return {"ok": False, "message": "RUNSTOP during the move -- stopped"}
                f = k / n
                f = f * f * (3 - 2 * f)       # ease in and out
                with self.lock:          # joints left out of idx keep their raw steps
                    for i, a0, a1 in zip(idx, start, goal):
                        self.jog.steps[i] = to_steps(i, a0 + (a1 - a0) * f)
                    self.jog.write()
                self.sleep(1.0 / MOVE_HZ)
            self.sleep(SETTLE_S)
            with self.lock:
                self.jog.refresh()
            report = []
            for i, a in zip(idx, goal):
                got = self.jog.read[i]
                report.append({"joint": params.JOINT_NAMES[i], "asked": round(a, 1),
                               "read": None if got is None else round(got, 1),
                               "ok": got is not None and abs(got - a) <= OFF_WARN_DEG})
            ok = all(r["ok"] for r in report)
            legs = ", ".join(params.LEG_NAMES[leg] for leg in sorted(plans))
            self.last = {"ok": ok, "joints": report, "legs": sorted(plans),
                         "message": f"done ({legs})" if ok
                         else "a joint did not reach its target"}
            return self.last
        finally:
            self.busy = False

    def relax(self):
        """Torque off on every powered joint. The robot drops."""
        with self.lock:
            for i in self.jog.active:
                self.jog.driver.bus.sync_write_torque(self.jog.ids[i], False)
            self.relaxed = True
        return {"ok": True, "message": "relaxed -- torque off"}

    def resume(self):
        with self.lock:
            ok = self.jog.resume()
            if ok:
                self.relaxed = False
        return {"ok": ok, "message": self.jog.message}

    # -- saved poses ---------------------------------------------------------

    def poses(self):
        if not self.poses_file.exists():
            return {}
        return json.loads(self.poses_file.read_text())

    def save_pose(self, name, leg, angles):
        name = str(name).strip()[:40]
        if not name:
            return {"ok": False, "message": "give the pose a name"}
        poses = self.poses()
        poses[name] = {"leg": params.LEG_NAMES[leg],
                       "joints": [round(float(a), 2) for a in angles]}
        self.poses_file.write_text(json.dumps(poses, indent=2) + "\n")
        return {"ok": True, "message": f"saved '{name}'"}

    def delete_pose(self, name):
        poses = self.poses()
        poses.pop(name, None)
        self.poses_file.write_text(json.dumps(poses, indent=2) + "\n")
        return {"ok": True, "message": f"deleted '{name}'"}

    # -- the page's view of everything --------------------------------------

    def state(self):
        legs = []
        for leg, leg_name in enumerate(params.LEG_NAMES):
            joints = []
            for j in range(3):
                i = leg * 3 + j
                lim = self.limits[i]
                now = self.jog.read[i]
                movable, note = (self.jog.joint_state(i) if i in self.jog.active
                                 else (False, self.jog.status(i)))
                joints.append({"name": params.JOINT_NAMES[i], "type": JOINTS[j],
                               "status": self.jog.status(i),
                               "movable": movable, "note": note,
                               "now": None if now is None else round(now, 1),
                               "lo": round(lim["lo"], 1), "hi": round(lim["hi"], 1),
                               "stops": lim["stops"], "source": lim["source"]})
            now = [jt["now"] for jt in joints]
            ok, reasons = self.foot_mode(leg)
            legs.append({
                "name": leg_name, "active": self.leg_active(leg), "joints": joints,
                "points": leg_points(leg, now) if None not in now else None,
                "foot_mode": ok, "foot_mode_reasons": reasons,
                "presets": {k: [round(v, 1) for v in p] for k, p in presets(leg).items()},
            })
        return {"legs": legs, "hardware": self.hardware, "busy": self.busy,
                "relaxed": self.relaxed, "runstop": bool(self.driver.runstopped),
                "runstop_clear": bool(getattr(self.driver, "runstop_clear", True)),
                "last": self.last, "poses": self.poses(),
                "geometry": {"L1": L1, "L2": L2, "L3": L3,
                             "body_length": params.BODY_LENGTH_MM,
                             "body_width": params.BODY_WIDTH_MM}}


def logical_now(session, i):
    """Convenience for tests: a joint's commanded angle."""
    return to_logical(i, session.jog.steps[i])
