"""Audio output: spoken alerts and the bark.

Two things matter here and both were getting silently wrong before:

1. **Device selection.** This Pi has three ALSA cards -- two HDMI outputs and
   the USB speaker -- and there is no ~/.asoundrc, so ALSA's default is
   card 0, HDMI. Anything played without an explicit device goes to a monitor
   that probably isn't plugged in. We look the USB card up BY NAME rather
   than hardcoding an index, because index order is not guaranteed across
   reboots or if a card is added.

2. **Never blocking the control loop.** Playback is fire-and-forget in a
   detached process. A 50Hz gait loop cannot afford to wait on audio, and a
   fault announcement must not delay the servo relax that follows it.
"""

import re
import shutil
import subprocess
import threading
import time
from pathlib import Path

SOUNDS_DIR = Path(__file__).resolve().parent.parent / "sounds"
VOICE_DIR = SOUNDS_DIR / "voice"

# Substrings identifying the USB speaker in /proc/asound/cards. The current
# unit reports as "UACDemoV1.0" (a Jieli USB audio chip); the generic hints
# cover a replacement speaker without needing a code change.
SPEAKER_HINTS = ("uacdemo", "usb-audio", "usb audio")

# Logical alert name -> file stem in sounds/voice/. Both .wav and .mp3 are
# accepted, so a user-recorded mp3 can drop straight in over a generated wav.
VOICE_LINES = {
    "critical_fault": "critical error. relaxing servos now. retrying in one minute.",
    "restarting": "restarting servos.",
    "giving_up": "repeated faults. shutting down.",
    "battery_low": "battery low.",
    "battery_critical": "battery critical. charge now.",
    "fallen": "I have fallen.",
    "stuck": "I am stuck.",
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


class Voice:
    """Speaks alerts through the USB speaker.

    Degrades quietly: with no speaker, no player, or no generated audio, it
    prints the line instead of raising. A missing sound file must never take
    down a safety monitor.
    """

    def __init__(self, card=None, enabled=True, cooldown_s=3.0, verbose=True):
        self.enabled = enabled
        self.verbose = verbose
        # Per-line cooldown, so a fault that re-trips every tick doesn't
        # stutter the same phrase into itself.
        self.cooldown_s = cooldown_s

        self.card = card if card is not None else find_speaker_card()
        # plughw, not hw: ALSA converts the rate / channels the file has to
        # whatever the speaker takes, instead of refusing to open.
        self.device = f"plughw:{self.card},0" if self.card is not None else None
        self._last_played = {}
        self._lock = threading.Lock()

        self._mpg123 = shutil.which("mpg123")
        self._aplay = shutil.which("aplay")

        if self.verbose:
            if self.card is None:
                print("Voice: no USB speaker found -- alerts will print only")
            else:
                print(f"Voice: USB speaker on card {self.card} ({self.device})")

    @property
    def available(self):
        return self.enabled and self.card is not None and bool(self._aplay or self._mpg123)

    # -- volume ------------------------------------------------------------

    def set_volume(self, percent):
        """Set the speaker's PCM volume, 0-100. Returns True on success."""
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
        """Play the alert registered under `name`. Non-blocking.

        Returns True if audio was actually started. `force` bypasses the
        cooldown -- used for terminal announcements that must not be dropped
        just because a related alert fired moments earlier.
        """
        if not force and not self._cooldown_ok(name):
            return False

        text = VOICE_LINES.get(name, name)
        path = resolve_line(name)

        if path is None or not self.available:
            # No audio available: surface the text so the operator still
            # learns what happened.
            reason = "no audio file" if path is None else "no speaker"
            print(f'  [voice: {reason}] "{text}"')
            return False

        if self.verbose:
            print(f'  [voice] "{text}"')
        return self.play_file(path)

    def play_file(self, path, force=False):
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
            subprocess.Popen(command,
                             stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL,
                             start_new_session=True)
            return True
        except Exception as exc:
            print(f"  [voice] playback failed: {exc}")
            return False

    def say_and_wait(self, name, timeout=10.0):
        """Play an alert and block until it finishes.

        Only for terminal announcements right before the process exits --
        otherwise the interpreter tears down mid-sentence and the operator
        hears half a word. Never call this from the control loop.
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
        """The dog bark, on the speaker rather than HDMI."""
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
            if now - last < self.cooldown_s:
                return False
            self._last_played[name] = now
            return True


def missing_lines():
    """Alert names with no audio file yet. Drop a .wav/.mp3 into sounds/voice/
    named for the line to fill one in."""
    return [name for name in VOICE_LINES if resolve_line(name) is None]
