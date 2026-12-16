"""Gait-tuning command-line options, shared by the programs that walk.

Try a stride, lift, step rate or duty from the command line before writing
it into params.py. tune_gait() applies them to a GaitEngine and prints how
close the tuned gait comes to the joint limits at full command.
"""

from qbi import params
from qbi.hardware.gait import GaitEngine, check_schedule
from qbi.hardware.ik import QBiKinematics


def add_gait_options(p):
    p.add_argument("--stride-mm", type=float, default=params.MAX_STRIDE_MM,
                   metavar="MM", help=f"step length at full command "
                   f"(default {params.MAX_STRIDE_MM:g})")
    p.add_argument("--step-height-mm", type=float,
                   default=params.MAX_STEP_HEIGHT_MM, metavar="MM",
                   help=f"how high each foot lifts (default {params.MAX_STEP_HEIGHT_MM:g})")
    p.add_argument("--freq", type=float, default=None, metavar="HZ",
                   help=f"step cycles per second (default trot "
                        f"{params.TROT_FREQ:g}, walk {params.WALK_FREQ:g})")
    p.add_argument("--duty", type=float, default=None, metavar="F",
                   help=f"fraction of each cycle a foot is on the ground "
                        f"(default trot {params.TROT_DUTY:g}, walk {params.WALK_DUTY:g})")


def _setting(args, name, default):
    value = getattr(args, name, None)
    return default if value is None else value


def _gait_name(args):
    return _setting(args, "gait", params.GAIT)


# Commands the reach check walks through: forward, back, spin both ways,
# curves, sideways -- each at full deflection.
REACH_COMMANDS = ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0),
                  (1, 1, 0), (1, -1, 0), (0, 0, 1), (0, 0, -1))


def reach_margin(args, ticks=300):
    """Smallest distance, in degrees, between any joint and its safe range
    while walking every REACH_COMMANDS at the tuned settings, and which
    joint it is. Negative = that command drives a joint past its limit (the
    servo driver clamps it and the foot path bends)."""
    probe = GaitEngine(
        stand_height_mm=_setting(args, "stand_height", params.STAND_HEIGHT_MM),
        stance_x_offset_mm=_setting(args, "stance_x_offset_mm", params.STANCE_X_OFFSET_MM),
        body_shift_y_mm=_setting(args, "body_shift_y_mm", params.BODY_SHIFT_Y_MM),
        gait=_gait_name(args))
    tune_gait(probe, args, check=False)
    probe.set_stand(True)
    ik = QBiKinematics()
    ik._warn = lambda message: None
    worst, where = float("inf"), ""
    for stride, turn, strafe in REACH_COMMANDS:
        probe.set_command(stride * probe.max_stride_mm,
                          turn * params.MAX_TURN_DEG,
                          strafe * params.MAX_STRAFE_MM)
        for _ in range(ticks):
            for leg, foot in enumerate(probe.update(params.CONTROL_DT)):
                for j, angle in enumerate(ik.solve_leg_ik(*foot, leg)):
                    lo, hi = params.SAFE_RANGE_DEG_BY_JOINT_TYPE[params.JOINT_TYPES[j]]
                    margin = min(angle - lo, hi - angle)
                    if margin < worst:
                        worst = margin
                        where = (f"{params.LEG_NAMES[leg]} {params.JOINT_TYPES[j]} "
                                 f"at {angle:.1f} deg (range {lo:g}..{hi:g})")
    return worst, where


def tune_gait(gait, args, check=True):
    """Apply the options to a GaitEngine. Raises ValueError for a setting the
    gait cannot run (a duty that lifts too many feet, a rate <= 0). With
    `check`, also prints the tuned gait and its joint margin."""
    gait.max_stride_mm = args.stride_mm
    gait.max_step_height_mm = args.step_height_mm
    if args.freq is not None:
        if args.freq <= 0:
            raise ValueError("--freq must be positive")
        gait.frequency = args.freq
    if args.duty is not None:
        check_schedule(_gait_name(args), gait.phases, args.duty)
        gait.duty = args.duty
    if not check:
        return
    margin, where = reach_margin(args)
    height = _setting(args, "stand_height", params.STAND_HEIGHT_MM)
    print(f"gait: {_gait_name(args)} {gait.frequency:g} Hz, duty {gait.duty:g}, "
          f"stride {gait.max_stride_mm:g} mm, lift {gait.max_step_height_mm:g} mm, "
          f"height {height:g} mm -> about {gait.max_stride_mm * gait.frequency:.0f} "
          f"mm/s at full stride")
    if margin < 0:
        print(f"  !! a full command drives {where} -- past its limit by "
              f"{-margin:.1f} deg. Shorten the stride or lower the body.")
    else:
        print(f"  joint margin at full command: {margin:.1f} deg ({where})")
