"""The question behind the benchmark: does the 50 Hz gait loop survive?

Runs the REAL RobotController (gait + IK, pure Python) at 50 Hz in the same
process as vision, as the behaviors do, so it fights for the same GIL. It is a
dry run: nothing can move. Without a driver the bus write is stood in for by a
4 ms sleep (the time measured on the USB adapter). With driver= (dry_bus's
ServoDriver on a simulated wire) the real driver code runs instead -- sync-write,
the 250k busy-wait, sync-read polls -- plus the safety monitor and the IMU, as
under --hardware.
"""

import threading
import time

import numpy as np

from qbi_behavior.qbi_controller_teleop import CONTROL_DT, RobotController

from .dry_bus import SilentVoice

BUS_S = 0.004


class ControlProbe:
    def __init__(self, driver=None, imu=None):
        monitor = None
        if driver is not None:
            from qbi_monitor.safety import SafetyMonitor
            monitor = SafetyMonitor(driver=driver, voice=SilentVoice(), verbose=False)
        self.driver, self.monitor = driver, monitor
        self.controller = RobotController(driver=driver, imu=imu, monitor=monitor,
                                          voice=SilentVoice() if driver is not None else None,
                                          verbose=False)
        self.controller.gait.set_stand(True)
        self.controller.manual_stride = 0.5
        self.controller.manual_turn = 0.2
        self._late, self._work = [], []
        self._overruns = 0
        self._running = False
        self._thread = None

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True,
                                        name="control")
        self._thread.start()

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=1.0)

    def reset(self):
        """Forget everything so far: the measured window starts now."""
        self._late, self._work = [], []
        self._overruns = 0

    def _loop(self):
        next_tick = time.monotonic()
        while self._running:
            next_tick += CONTROL_DT
            pause = next_tick - time.monotonic()
            if pause > 0:
                time.sleep(pause)
            woke = time.monotonic()
            self.controller.step()
            done = time.monotonic()
            if self.driver is None:
                time.sleep(BUS_S)
            self._late.append(woke - next_tick)
            self._work.append(done - woke)
            if time.monotonic() > next_tick + CONTROL_DT:   # missed the next tick
                self._overruns += 1
                next_tick = time.monotonic()

    def summary(self):
        late = np.array(self._late) * 1e3
        work = np.array(self._work) * 1e3
        if not len(late):
            return {}
        return {"ticks": len(late), "missed": self._overruns,
                "late_p50_ms": float(np.percentile(late, 50)),
                "late_p99_ms": float(np.percentile(late, 99)),
                "late_max_ms": float(late.max()),
                "work_p50_ms": float(np.percentile(work, 50)),
                "work_p99_ms": float(np.percentile(work, 99)),
                "work_max_ms": float(work.max()),
                **self._bus_summary()}

    def _bus_summary(self):
        if self.driver is None:
            return {}
        wire = self.driver.bus.port.ser
        cached = [s for s in self.driver._state_cache if s is not None]
        return {"dry_bus_packets": wire.packets_out,
                "servos_with_state": len(cached),
                "safety_state": str(self.monitor.state.name) if self.monitor else None}
