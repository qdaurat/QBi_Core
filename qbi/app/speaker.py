"""The speaker: the app's microphone, sounds and spoken alerts, one at a time.

The USB speaker is an exclusive ALSA device, so whoever opens it second gets
silence. While the server runs everything goes through here, and the rule
is: a person talking wins. Talking cuts off a bark, and a bark during a talk
is dropped.
"""

import os
import subprocess
import time

from qbi import params
from qbi.monitor.voice import SOUNDS_DIR, Voice

# Bytes of microphone audio per second: 16-bit mono.
PCM_BYTES_PER_S = params.APP_PCM_RATE * 2


class Speaker:
    """Never blocks: it is called from the server's event loop."""

    def __init__(self, voice=None, popen=subprocess.Popen,
                 clock=time.monotonic):
        self.voice = voice if voice is not None else Voice()
        self._popen = popen
        self._clock = clock
        self._player = None
        self._draining = None
        self.talking = False
        self._queued_until = 0.0
        self._last_audio = 0.0
        self._last_bark = None
        self._last_sound = None
        self._pending = b""
        self.dropped_bytes = 0

    @property
    def available(self):
        return self.voice.available

    # -- one-shot sounds -----------------------------------------------------

    def bark(self):
        now = self._clock()
        if self.talking or (self._last_bark is not None
                            and now - self._last_bark < params.BARK_MIN_GAP_S):
            return False
        self._last_bark = now
        self._free_device()
        return self.voice.bark(force=True)

    def sounds(self):
        """The app's sounds there are files for, in the app's order."""
        return [name for name, file in params.APP_SOUNDS.items()
                if (SOUNDS_DIR / file).exists()]

    def play(self, name):
        """One of params.APP_SOUNDS. A new sound cuts off the one playing."""
        if name == "bark":
            return self.bark()
        now = self._clock()
        if (self.talking or name not in self.sounds()
                or (self._last_sound is not None
                    and now - self._last_sound < params.APP_SOUND_MIN_GAP_S)):
            return False
        self._last_sound = now
        self._free_device()
        return self.voice.play_file(SOUNDS_DIR / params.APP_SOUNDS[name])

    def say(self, name):
        if self.talking:
            return False
        self._free_device()
        return self.voice.say(name, force=True)

    # -- the app's microphone --------------------------------------------------

    def start_talk(self):
        self.stop_talk()
        self._free_device()
        self.talking = True
        self._pending = b""
        now = self._clock()
        self._queued_until = self._last_audio = now
        # No ALSA card (the --sim stand-in): sounds play, the microphone not.
        if not self.available or getattr(self.voice, "card", None) is None:
            return
        try:
            self._player = self._popen(
                # plughw, not hw: the speaker has no 16 kHz mono mode of its
                # own, and plughw converts.
                ["aplay", "-q", "-t", "raw", "-f", "S16_LE", "-c", "1",
                 "-r", str(params.APP_PCM_RATE), "-D", f"plughw:{self.voice.card},0",
                 f"--buffer-time={params.APP_ALSA_BUFFER_US}"],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL)
            os.set_blocking(self._player.stdin.fileno(), False)
        except OSError as exc:
            print(f"speaker: could not start aplay: {exc}", flush=True)
            self._player = None

    def feed(self, pcm):
        """Queue one chunk of microphone audio."""
        if not self.talking:
            return
        pcm = pcm[:len(pcm) // 2 * 2]
        now = self._clock()
        self._last_audio = now
        self._queued_until = max(now, self._queued_until)
        if self._queued_until - now > params.APP_MAX_QUEUED_AUDIO_S:
            self.dropped_bytes += len(pcm)
            return
        self._queued_until += len(pcm) / PCM_BYTES_PER_S
        if self._player is None:
            return
        # Raw PCM has no framing, so half a sample lost shifts every one
        # after it into noise. A short write keeps its tail for next time,
        # and a chunk is only ever dropped whole.
        if len(self._pending) > PCM_BYTES_PER_S:
            self.dropped_bytes += len(pcm)
            pcm = b""
        data = self._pending + pcm
        try:
            written = os.write(self._player.stdin.fileno(), data)
        except BlockingIOError:
            written = 0
        except OSError:
            print("speaker: aplay stopped", flush=True)
            self._close_player()
            return
        self._pending = data[written:]

    def stop_talk(self):
        self.talking = False
        self._close_player()

    def expire(self):
        """End a talk whose audio stopped coming. Returns True if it did."""
        if (self.talking
                and self._clock() - self._last_audio > params.APP_TALK_STALE_S):
            self.stop_talk()
            return True
        return False

    def _close_player(self):
        player, self._player = self._player, None
        self._pending = b""
        if player is not None:
            try:
                # aplay plays out what it has buffered, then exits.
                player.stdin.close()
            except OSError:
                pass
            self._draining = player

    def _free_device(self):
        """Cut off whatever is still sounding, so the next one can open the
        device: a bark, or the last fraction of a second of a talk."""
        self.voice.silence()
        player, self._draining = self._draining, None
        if player is not None and player.poll() is None:
            player.terminate()
            try:
                player.wait(0.2)
            except subprocess.TimeoutExpired:
                player.kill()

    def close(self):
        self.stop_talk()
        self._free_device()
