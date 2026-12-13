"""Minimal SSD1306 128x64 OLED driver -- stdlib only, straight to /dev/i2c-N.

Takes the eye as 128 portrait rows of 64 pixels (see renderer). Because the
panel is mounted turned 90 degrees, each portrait row IS one of the chip's
128 columns, and the chip's 8 pages are that row's 8 bytes -- so packing a
frame is a join and eight slices, no per-pixel loop.

Which way the panel is turned is handled by the chip itself (segment remap
+ COM scan direction), so it costs nothing per frame. Only what changed is
sent: at the Pi's default 100 kHz I2C a full frame takes ~90 ms. On the PHAT
each eye has its own bus (params.EYES_PANELS), opened by number here.

Like every driver here it never raises on construction: check `.available`.
"""

import fcntl
import os

I2C_SLAVE = 0x0703      # ioctl: the address later reads/writes go to
CHUNK = 128             # bytes per I2C write, so other bus users get a turn
                        # (no longer the IMU on the PHAT, but still cheap)
MERGE_GAP = 6           # changed rows this close go out as one window

# (segment remap, COM scan) per mount, keyed by which side the 4-pin header
# is on, seen from the FRONT. A portrait image is the chip's image
# transposed; exactly one flip turns that into a rotation rather than a
# mirror, and WHICH flip decides whether the eye comes out upright.
MOUNTS = {"left": (0xA0, 0xC8), "right": (0xA1, 0xC0)}


def pack(rows):
    """128 portrait rows -> the chip's 1024-byte, page-major frame."""
    columns = b"".join(row.to_bytes(8, "little") for row in rows)
    return b"".join(columns[page::8] for page in range(8))


def dirty_windows(old, new):
    """(col0, col1, page0, page1) boxes, inclusive, covering every change."""
    runs = []
    for i, (a, b) in enumerate(zip(old, new)):
        if a != b:
            if runs and i - runs[-1][1] <= MERGE_GAP:
                runs[-1][1] = i
            else:
                runs.append([i, i])
    windows = []
    for c0, c1 in runs:
        diff = 0
        for i in range(c0, c1 + 1):
            diff |= old[i] ^ new[i]
        low = (diff & -diff).bit_length() - 1
        windows.append((c0, c1, low // 8, (diff.bit_length() - 1) // 8))
    return windows


class SSD1306:
    def __init__(self, bus=1, address=0x3C, pins="left", contrast=0x7F,
                 verbose=True):
        self.address, self.verbose, self.errors = address, verbose, 0
        seg, com = MOUNTS[pins]
        self._setup = (
            0xAE,                    # display off while we set up
            0xD5, 0x80, 0xA8, 0x3F,  # clock; 64 rows
            0xD3, 0x00, 0x40,        # no offset, start at line 0
            0x8D, 0x14,              # charge pump on: the module has no boost
            0x20, 0x00,              # horizontal addressing (windows fill by page)
            seg, com,                # orientation, see MOUNTS
            0xDA, 0x12,              # COM pin layout for 128x64
            0x81, contrast & 0xFF,
            0xD9, 0xF1, 0xDB, 0x40,  # precharge, VCOM level: datasheet values
            0x2E, 0xA4, 0xA6,        # no scrolling, show RAM, not inverted
        )
        self._fd, self._last = None, None
        try:
            self._fd = os.open(f"/dev/i2c-{bus}", os.O_RDWR)
            fcntl.ioctl(self._fd, I2C_SLAVE, address)
            self._start()
        except OSError as exc:
            self.close()
            if verbose:
                print(f"SSD1306: no panel at {hex(address)} on i2c-{bus} "
                      f"({exc.strerror or exc})")

    @property
    def available(self):
        return self._fd is not None

    def show(self, rows):
        """Send whatever changed since the last frame."""
        if self._fd is None or rows == self._last:
            return
        try:
            if self._last is None:
                self._start()
            frame = pack(rows)
            for window in dirty_windows(self._last, rows):
                self._write(frame, *window)
            self._last = list(rows)
        except OSError as exc:
            # A loose connector: count it, then re-init + full frame next time.
            self.errors += 1
            self._last = None
            if self.verbose and self.errors % 50 == 1:
                print(f"SSD1306 {hex(self.address)}: write failed ({exc}) "
                      f"[{self.errors} total]")

    def close(self):
        """Panel off -- it would otherwise hold the last frame forever."""
        if self._fd is None:
            return
        try:
            self._command(0xAE)
        except OSError:
            pass
        os.close(self._fd)
        self._fd = None

    def _start(self):
        self._command(*self._setup)
        self._write(bytes(1024), 0, 127, 0, 7)    # clear RAM before lighting up
        self._command(0xAF)
        self._last = [0] * 128

    def _command(self, *codes):
        os.write(self._fd, bytes((0x00, *codes)))

    def _write(self, frame, c0, c1, p0, p1):
        self._command(0x21, c0, c1, 0x22, p0, p1)
        data = b"".join(frame[p * 128 + c0:p * 128 + c1 + 1]
                        for p in range(p0, p1 + 1))
        for i in range(0, len(data), CHUNK):
            os.write(self._fd, b"\x40" + data[i:i + CHUNK])
