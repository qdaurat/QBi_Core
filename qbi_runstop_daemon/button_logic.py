"""The button's meaning, as a pure state machine. No I/O, no clock of its own:
it is fed edges and the time, and answers with actions. Tested with a fake
clock in qbi_dev_tests/test_runstop.py.

    press (board on, running)    -> "stop"       at once, on the press itself
    short re-press while stopped -> "resume"     on release, if < RESUME_MAX_PRESS_S
    held SHUTDOWN_HOLD_S         -> "shutdown"   while still held (LED 5 Hz = let go)
    release between the two      -> nothing      (ambiguous, so stay stopped)

Stopping happens on press-DOWN, so it waits on nothing: the robot goes limp
~32 ms after the finger lands (the LTC2955's own debounce), and a long press
that turns into a shutdown has already made the robot safe. Resuming is the
only action decided on release, because only then is it known to be short.

A button already held when the daemon starts (held through boot, say) is
ignored until it is released, so it can neither stop nor shut down.
"""

STOP = "stop"
RESUME = "resume"
SHUTDOWN = "shutdown"


class ButtonLogic:
    def __init__(self, shutdown_hold_s, resume_max_press_s, stopped=False):
        if resume_max_press_s >= shutdown_hold_s:
            raise ValueError("resume window must end before the shutdown hold")
        self.shutdown_hold_s = shutdown_hold_s
        self.resume_max_press_s = resume_max_press_s
        self.stopped = stopped
        self.shutting_down = False
        self._pressed_at = None
        self._was_stopped = False
        self._ignore_until_release = False

    def start(self, held):
        """Call once with the line's level at startup (held = pressed now)."""
        self._ignore_until_release = bool(held)

    def held_for(self, now):
        return None if self._pressed_at is None else now - self._pressed_at

    def press(self, now):
        if self.shutting_down or self._ignore_until_release:
            return []
        if self._pressed_at is not None:
            return []             # a duplicate edge: already pressed
        self._pressed_at = now
        self._was_stopped = self.stopped
        if not self.stopped:
            self.stopped = True
            return [STOP]
        return []

    def tick(self, now):
        if (self._pressed_at is not None and not self.shutting_down
                and now - self._pressed_at >= self.shutdown_hold_s):
            self.shutting_down = True
            self.stopped = True
            return [SHUTDOWN]
        return []

    def release(self, now):
        if self._ignore_until_release:
            self._ignore_until_release = False
            return []
        if self._pressed_at is None:
            return []
        # A tick may have been missed (a busy CPU): settle the hold first.
        actions = self.tick(now)
        held = now - self._pressed_at
        self._pressed_at = None
        if actions or self.shutting_down:
            return actions
        if self._was_stopped and held < self.resume_max_press_s:
            self.stopped = False
            return [RESUME]
        return []

    # -- software requests (qbi_runstop --trigger / --clear) --------------------

    def software_stop(self):
        if self.shutting_down or self.stopped:
            return []
        self.stopped = True
        return [STOP]

    def software_clear(self):
        if self.shutting_down or not self.stopped or self._pressed_at is not None:
            return []
        self.stopped = False
        return [RESUME]
