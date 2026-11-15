"""A stand-in panel that draws the eye in the terminal, for working over SSH
with no OLED wired up. Same show(rows) / close() as SSD1306.

Shrunk 2x: each character is 2 pixels across and 4 down (two half-blocks),
so one eye is 32x32 characters. Drawn as seen from the FRONT, so the
robot's left eye is on your right.
"""

import sys

CHARS = " ▀▄█"      # indexed by top pixel | bottom pixel << 1
EYE_COLS = 32
GAP = 6


class TerminalDisplay:
    available = True
    _cleared = False    # shared: whichever eye draws first clears the screen

    def __init__(self, side, out=sys.stdout):
        self.column = 1 + (EYE_COLS + GAP if side == "left" else 0)
        self.out = out
        self._last = None

    def show(self, rows):
        if rows == self._last:
            return
        if not TerminalDisplay._cleared:
            self.out.write("\x1b[2J\x1b[?25l")      # clear, hide the cursor
            TerminalDisplay._cleared = True
        self._last = list(rows)
        lines = []
        for j in range(len(rows) // 4):
            top, bottom = rows[4 * j + 1], rows[4 * j + 3]
            text = "".join(CHARS[(top >> x & 1) | (bottom >> x & 1) << 1]
                           for x in range(0, 64, 2))
            lines.append(f"\x1b[{j + 1};{self.column}H{text}")
        self.out.write("".join(lines))
        self.out.flush()

    def close(self):
        self.out.write(f"\x1b[{len(self._last or ()) // 4 + 2};1H\x1b[?25h")
        self.out.flush()
