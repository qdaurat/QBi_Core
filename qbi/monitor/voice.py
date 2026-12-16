"""Audio out: spoken alerts and the bark, on the USB speaker.

ALSA's default on this Pi is card 0, HDMI (cards 0/1 are HDMI, there is no
~/.asoundrc), so anything played without a device goes nowhere audible. The
USB speaker is therefore found BY NAME in /proc/asound/cards, since card
order is not guaranteed. Playback is a detached process: the 50 Hz loop never
waits on audio, and an alert never delays the servo relax that follows it.

Alerts play sounds/voice/<name>.wav|.mp3|.ogg; with no file (or no speaker)
the line is printed instead.
"""

import re
import shutil
import subprocess
import threading
import time
from pathlib import Path
from qbi import paths

SOUNDS_DIR = paths.SOUNDS
VOICE_DIR = SOUNDS_DIR / "voice"

# Substrings identifying the USB speaker in /proc/asound/cards. The fitted one
# reports as "UACDemoV1.0"; the generic hints cover a replacement.
SPEAKER_HINTS = ("uacdemo", "usb-audio", "usb audio")

# Alert name (= file stem in sounds/voice/) -> what it says, printed when
# there is no file to play.
VOICE_LINES = {
    "critical_fault": "critical error. relaxing servos now. retrying in one minute.",
    "restarting": "restarting servos.",
    "giving_up": "repeated faults. shutting down.",
    "battery_low": "battery low.",
    "battery_critical": "battery critical. charge now.",
}

_AUDIO_EXTENSIONS = (".wav", ".mp3", ".ogg")


def find_speaker_card():
    """ALSA card index of the USB speaker, or None if it isn't present.

    Parses /proc/asound/cards, which lists every card as
        ' 2 [UACDemoV10     ]: USB-Audio - UACDemoV1.0'
    """
    try:
        text = Path("/proc/asound/cards").read_text()
    except OSError:
        return None

    for line in text.splitlines():
        match = re.match(r"\s*(\d+)\s+\[([^\]]*)\]:\s*(.*)", line)
        if not match:
            continue
        index, short_name, description = match.groups()
        haystack = f"{short_name} {description}".lower()
        if any(hint in haystack for hint in SPEAKER_HINTS):
            return int(index)
    return None


def resolve_line(name):
    """Path to the audio file for a logical alert name, or None if missing."""
    for extension in _AUDIO_EXTENSIONS:
        candidate = VOICE_DIR / f"{name}{extension}"
        if candidate.exists():
            return candidate
    return None


def missing_lines():
    """Alert names with no audio file in sounds/voice/ yet."""
    return [name for name in VOICE_LINES if resolve_line(name) is None]


class Voice:
    """Speaks alerts through the USB speaker.

    Never raises: with no speaker, player or sound file it prints the line,
    because a missing sound must never take down the safety monitor.
    """

    # Per-line cooldown, so a fault that re-trips every tick doesn't stutter.
    COOLDOWN_S = 3.0

    def __init__(self, card=None, verbose=True):
        self.verbose = verbose

        self.card = card if card is not None else find_speaker_card()
        # plughw, not hw: ALSA converts the rate / channels the file has to
        # whatever the speaker takes, instead of refusing to open.
        self.device = f"plughw:{self.card},0" if self.card is not None else None
        self._last_played = {}
        self._lock = threading.Lock()
        self._playing = None          # the last play_file() process

        self._mpg123 = shutil.which("mpg123")
        self._aplay = shutil.which("aplay")

        if self.verbose:
            if self.card is None:
                print("Voice: no USB speaker found -- alerts will print only")
            else:
                print(f"Voice: USB speaker on card {self.card} ({self.device})")

    @property
    def available(self):
        return self.card is not None and bool(self._aplay or self._mpg123)

    def set_volume(self, percent):
        """Set the speaker's PCM volume, 0-100. True on success."""
        if self.card is None:
            return False
        try:
            subprocess.run(
                ["amixer", "-c", str(self.card), "-q", "set", "PCM", f"{int(percent)}%"],
                check=True, capture_output=True, timeout=5)
            return True
        except Exception as exc:
            if self.verbose:
                print(f"Voice: could not set volume: {exc}")
            return False

    # -- playback ----------------------------------------------------------

    def say(self, name, force=False):
        """Play the alert `name`. Non-blocking; True if audio started.

        `force` bypasses the cooldown, for announcements that must not be
        dropped because a related alert fired moments earlier.
        """
        if not force and not self._cooldown_ok(name):
            return False

        text = VOICE_LINES.get(name, name)
        path = resolve_line(name)

        if path is None or not self.available:
            reason = "no audio file" if path is None else "no speaker"
            print(f'  [voice: {reason}] "{text}"')
            return False

        if self.verbose:
            print(f'  [voice] "{text}"')
        return self.play_file(path)

    def play_file(self, path):
        """Play an arbitrary audio file on the speaker. Non-blocking."""
        path = Path(path)
        if not path.exists():
            print(f"  [voice] missing audio file: {path}")
            return False
        if not self.available:
            return False

        command = self._player_command(path)
        if command is None:
            return False
        try:
            self._playing = subprocess.Popen(command,
                                             stdout=subprocess.DEVNULL,
                                             stderr=subprocess.DEVNULL,
                                             start_new_session=True)
            return True
        except Exception as exc:
            print(f"  [voice] playback failed: {exc}")
            return False

    def silence(self, timeout=0.2):
        """Cut off whatever play_file() last started and wait for the device
        to be free: it is exclusive, so the next sound needs it closed."""
        playing, self._playing = self._playing, None
        if playing is None or playing.poll() is not None:
            return
        playing.terminate()
        try:
            playing.wait(timeout)
        except subprocess.TimeoutExpired:
            playing.kill()

    def say_and_wait(self, name, timeout=10.0):
        """Play an alert and block until it finishes.

        Only for terminal announcements just before the process exits, so it
        is not cut off mid-word. Never from the control loop.
        """
        path = resolve_line(name)
        text = VOICE_LINES.get(name, name)
        if path is None or not self.available:
            print(f'  [voice] "{text}"')
            return False
        command = self._player_command(path)
        if command is None:
            return False
        if self.verbose:
            print(f'  [voice] "{text}"')
        try:
            subprocess.run(command, stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, timeout=timeout)
            return True
        except Exception:
            return False

    def bark(self, force=False):
        """Play sounds/dog-bark.mp3. Non-blocking."""
        if not force and not self._cooldown_ok("bark"):
            return False
        return self.play_file(SOUNDS_DIR / "dog-bark.mp3")

    def _player_command(self, path):
        """aplay for wav, mpg123 for compressed -- both pinned to the card."""
        suffix = path.suffix.lower()
        if suffix == ".wav" and self._aplay:
            return [self._aplay, "-q", "-D", self.device, str(path)]
        if self._mpg123:
            # -o alsa: without it mpg123 tries JACK first, which is not
            # running here, and dies (segfault) without a sound.
            return [self._mpg123, "-q", "-o", "alsa", "-a", self.device, str(path)]
        if self._aplay:
            return [self._aplay, "-q", "-D", self.device, str(path)]
        return None

    def _cooldown_ok(self, name):
        with self._lock:
            now = time.monotonic()
            last = self._last_played.get(name, 0.0)
            if now - last < self.COOLDOWN_S:
                return False
            self._last_played[name] = now
            return True
