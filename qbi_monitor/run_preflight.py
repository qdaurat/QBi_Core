#!/usr/bin/env python3
"""Pre-flight check: is the robot healthy enough to run?

    python3 -m qbi_monitor.run_preflight
    python3 -m qbi_monitor.run_preflight --no-servos    # skip the bus

Checks battery, all 12 servos (response, temperature, fault flags), the IMU,
the speaker, and the camera. Run it before letting the robot loose, or when
something is behaving oddly and you want to know which subsystem to blame.

Exit code is 0 only if everything a run actually needs is working.
"""

import argparse
import sys

from qbi_hardware import qbi_robot_parameters as params

PASS, WARN, FAIL = "PASS", "WARN", "FAIL"
_MARK = {PASS: "ok  ", WARN: "warn", FAIL: "FAIL"}


class Checklist:
    """Collects results and decides the overall verdict."""

    def __init__(self):
        self.results = []

    def add(self, name, status, detail=""):
        self.results.append((name, status, detail))
        print(f"  [{_MARK[status]}] {name:<22} {detail}")
        return status

    @property
    def failed(self):
        return [r for r in self.results if r[1] is FAIL]

    @property
    def warned(self):
        return [r for r in self.results if r[1] is WARN]


def build_parser():
    p = argparse.ArgumentParser(
        description="Check every QBi subsystem before a run.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__)
    p.add_argument("--no-servos", action="store_true", help="skip the servo bus")
    p.add_argument("--no-imu", action="store_true", help="skip the IMU")
    p.add_argument("--no-camera", action="store_true", help="skip the camera")
    p.add_argument("--no-audio", action="store_true", help="skip the speaker")
    p.add_argument("--speak", action="store_true",
                   help="actually play a line through the speaker")
    p.add_argument("--volume", type=int, default=None, metavar="PCT",
                   help="set speaker volume before --speak (0-100). Omitted, "
                        "the system volume is left untouched")
    p.add_argument("--port", default=params.SERIAL_PORT)
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    checklist = Checklist()

    print("\nQBi pre-flight\n" + "-" * 52)

    if not args.no_servos:
        _check_servos(checklist, args.port)
    if not args.no_imu:
        _check_imu(checklist)
    if not args.no_audio:
        _check_audio(checklist, args.speak, args.volume)
    if not args.no_camera:
        _check_camera(checklist)

    print("-" * 52)
    if checklist.failed:
        print(f"\n{len(checklist.failed)} check(s) FAILED -- fix before running:")
        for name, _, detail in checklist.failed:
            print(f"  - {name}: {detail}")
        return 1
    if checklist.warned:
        print(f"\nReady, with {len(checklist.warned)} warning(s).")
        return 0
    print("\nAll good.")
    return 0


def _check_servos(checklist, port):
    from qbi_hardware.servo_driver import ServoDriver
    from .battery import percent_from_voltage, CRITICAL_PERCENT, LOW_PERCENT
    from .servo_health import ServoHealthMonitor

    driver = ServoDriver(port=port, verbose=False)
    try:
        driver.open()
    except Exception as exc:
        checklist.add("servo bus", FAIL, _explain_bus_failure(port, exc))
        return

    try:
        states = driver.read_all_states()
        responding = [i for i, s in enumerate(states) if s is not None]
        missing = [driver.joint_names[i] for i, s in enumerate(states) if s is None]

        if not responding:
            checklist.add("servo bus", FAIL, "no servos replied")
            return
        if missing:
            checklist.add("servo bus", FAIL,
                          f"{len(responding)}/{len(states)} replied, "
                          f"missing: {', '.join(missing)}")
        else:
            checklist.add("servo bus", PASS, f"all {len(states)} responding")

        health = ServoHealthMonitor(joint_names=driver.joint_names,
                                    servo_ids=driver.servo_ids)
        health.adopt_servo_limits(driver)
        for index, state in enumerate(states):
            health.note(index, state)
        report = health.check()

        if report.overheating:
            checklist.add("servo temperature", FAIL,
                          f"{report.hottest_c:.0f}C -- {', '.join(report.overheating)}")
        elif report.hot:
            checklist.add("servo temperature", WARN,
                          f"{report.hottest_c:.0f}C -- {', '.join(report.hot)}")
        else:
            checklist.add("servo temperature", PASS,
                          f"hottest {report.hottest_c:.0f}C "
                          f"(limit {health.max_temp_c:.0f}C)")

        if report.faulted:
            checklist.add("servo faults", FAIL, "; ".join(report.faulted))
        else:
            checklist.add("servo faults", PASS, "none")

        voltages = [s.voltage for s in states if s is not None]
        voltage = min(voltages)
        percent = percent_from_voltage(voltage)
        detail = f"{voltage:.2f}V ({percent:.0f}%)"
        if percent <= CRITICAL_PERCENT:
            checklist.add("battery", FAIL, detail + " -- charge now")
        elif percent <= LOW_PERCENT:
            checklist.add("battery", WARN, detail + " -- recharge soon")
        else:
            checklist.add("battery", PASS, detail)
    finally:
        driver.close(relax=False)


def _explain_bus_failure(port, exc):
    """Turn a bare serial error into the thing you actually need to fix.

    The Pi's header UART ships as a Linux console, so on a fresh PCB build
    the most common failure isn't wiring at all -- it's a getty holding the
    port. A raw 'Permission denied' sends you hunting the wrong problem.
    """
    from pathlib import Path
    import subprocess

    message = str(exc)
    device = Path(port)
    hints = []

    unit = f"serial-getty@{device.name}.service"
    try:
        active = subprocess.run(["systemctl", "is-active", unit],
                                capture_output=True, text=True,
                                timeout=5).stdout.strip()
        if active == "active":
            hints.append(f"a login console ({unit}) is holding this port -- "
                         f"'sudo systemctl disable --now {unit}'")
    except Exception:
        pass

    try:
        if "console=serial" in Path("/boot/firmware/cmdline.txt").read_text():
            hints.append("the kernel console is on this port -- remove "
                         "console=serial0 from /boot/firmware/cmdline.txt")
    except OSError:
        pass

    if "Permission" in message and not hints:
        hints.append("check you are in the 'dialout' group")
    if not device.exists():
        hints.append(f"{port} does not exist -- is the PCB connected? "
                     f"(USB adapter is --port /dev/ttyUSB0)")

    return message + ("  |  " + "; ".join(hints) if hints else "")


def _check_imu(checklist):
    from qbi_imu.bno085 import BNO085
    from .fall_detector import total_tilt_deg

    imu = BNO085(verbose=False)
    if not imu.available:
        checklist.add("IMU", FAIL, "not found on I2C (try i2cdetect -y 1)")
        return

    imu.start()
    try:
        import time
        time.sleep(0.4)   # let the fusion settle
        sample = imu.sample()
        tilt = total_tilt_deg(sample.roll, sample.pitch)
        magnitude = sum(a * a for a in sample.accel) ** 0.5

        checklist.add("IMU", PASS,
                      f"0x{imu.address:02x}, tilt {tilt:.0f}deg, "
                      f"|a| {magnitude:.1f} m/s2")
        # Gravity should read ~9.8 at rest; a long way off means the sensor
        # is mis-scaled or still calibrating, which would break fall detection.
        if abs(magnitude - 9.81) > 2.0:
            checklist.add("IMU gravity", WARN,
                          f"|a| = {magnitude:.1f}, expected ~9.8 at rest")
        if tilt > 25.0:
            checklist.add("IMU level", WARN,
                          f"{tilt:.0f}deg from vertical -- is the robot level? "
                          f"fall detection assumes upright is ~0")
    finally:
        imu.stop()


def _check_audio(checklist, speak, volume=None):
    from .voice import Voice, missing_lines

    voice = Voice(verbose=False)
    if voice.card is None:
        checklist.add("speaker", WARN,
                      "no USB speaker found -- alerts will print only")
        return

    absent = missing_lines()
    if absent:
        checklist.add("speaker", WARN,
                      f"card {voice.card}, but missing audio: {', '.join(absent)} "
                      f"(run make_voice_lines)")
    else:
        checklist.add("speaker", PASS, f"card {voice.card}, all lines present")

    if speak:
        # Only touch the system volume when explicitly asked -- a preflight
        # that quietly turned the speaker down to 10% and left it there made
        # every later bark inaudible.
        if volume is not None:
            voice.set_volume(volume)
        voice.say_and_wait("restarting")


def _check_camera(checklist):
    from qbi_vision.camera import Camera, CameraError

    try:
        with Camera(verbose=False) as camera:
            frame, _ = camera.read_new(0, timeout=5.0)
            if frame is None:
                checklist.add("camera", FAIL, "opened but delivered no frames")
                return
            brightness = float(frame.mean())
            detail = f"{frame.shape[1]}x{frame.shape[0]}, brightness {brightness:.0f}"
            if brightness < 5:
                checklist.add("camera", WARN, detail + " -- lens covered?")
            else:
                checklist.add("camera", PASS, detail)
    except CameraError as exc:
        checklist.add("camera", FAIL, str(exc).splitlines()[0])
    except Exception as exc:
        checklist.add("camera", FAIL, f"{type(exc).__name__}: {exc}")


if __name__ == "__main__":
    sys.exit(main())
