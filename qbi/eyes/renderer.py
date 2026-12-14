"""Draws one eye as 128 rows of 64 pixels -- pure math, no I/O.

The panel is mounted portrait, so the canvas is 64 wide by 128 tall, as
seen from IN FRONT of the robot. Each row is one Python int whose bit x is
pixel x, and every shape on a row is one run of set bits -- so drawing is a
few integer ops per row and needs neither PIL nor numpy.

Canvas +x is your right as you face the robot, which is the ROBOT's left:
the same direction as +y in the robot's REP-103 frame. Gaze follows it.

No hard corners: the white of the eye is drawn SMOOTH_PX smaller than asked
and then grown back by the same amount. Growing rounds everything it
touches, so every place a lid meets the outline comes back as a curve.
"""

import math
from functools import lru_cache

W, H = 64, 128
CX, CY = W / 2, H / 2
FULL = (1 << W) - 1

EYE_A, EYE_B = 28.0, 45.0     # eye half-width / half-height at width = open = 1
EYE_ROUNDNESS = 3.0           # outline: 2 = oval, 3 = potato, 4 = rounded rectangle
PUPIL_R = 11.0                # pupil radius at pupil = 1
PUPIL_MARGIN = 3.0            # white always kept between pupil and outline
PUPIL_MIN_OPEN = 0.15         # below this the pupil is dropped...
CLOSED_B = 1.5                # ...so a shut eye is a clean 2px line
CUT_A, CUT_B = 1.25, 1.0      # the happy lower lid, relative to the eye
LID_BEND = 0.25               # top lid arches: its ends sit this many half-heights lower
SMOOTH_PX = 5                 # every corner is rounded to at least this radius


def render(shape, side="left"):
    """128 row bitmasks for one eye. `side` is the robot's left/right eye.

    Lid slant is measured OUTWARD, so a mood mirrors between the eyes (sad
    droops both outer corners) -- but gaze is NOT mirrored, so both pupils
    look the same way. A plain image mirror would make them cross.
    """
    rows = list(_white(shape.open, shape.width, shape.lid_top,
                       shape.lid_slant, shape.lid_bottom, side))
    a, b = EYE_A * shape.width, max(EYE_B * shape.open, CLOSED_B)
    r = PUPIL_R * shape.pupil
    if shape.open <= PUPIL_MIN_OPEN or r <= 0:
        return rows
    ry = r * min(shape.open, 1.0)
    gx, gy = _unit_disc(shape.gaze_x, shape.gaze_y)
    px = CX + gx * max(a - r - PUPIL_MARGIN, 0.0)
    py = CY - gy * max(b - ry - PUPIL_MARGIN, 0.0)
    for y in range(max(int(py - ry), 0), min(int(py + ry) + 1, H)):
        rows[y] &= ~chord(px, py, r, ry, y + 0.5)
    return rows


@lru_cache(maxsize=32)
def _white(open_, width, lid_top, lid_slant, lid_bottom, side):
    """The white of the eye, corners rounded. Cached, because while the eyes
    only glance around the pupil is the one thing that changes."""
    a, b = EYE_A * width, max(EYE_B * open_, CLOSED_B)
    grow = min(SMOOTH_PX, int(b / 2))           # a shut eye stays a line

    outward = 1 if side == "left" else -1
    k = lid_slant * outward * b / a             # lid tilt (+ = outer side lower)
    c = LID_BEND * b / (a * a)                  # lid arch
    lid_y = CY - b * (1 + LID_BEND) + lid_top * 2.0 * b
    lid_y += grow * math.sqrt(1 + k * k)        # every edge moved IN by `grow`...
    cut_cy = CY + b - lid_bottom * 2.0 * b + CUT_B * b

    rows = []
    for y in range(H):
        yc = y + 0.5                            # sample at the pixel centre
        row = chord(CX, CY, a - grow, b - grow, yc, EYE_ROUNDNESS)
        if row:
            row &= _below_lid(yc, lid_y, k, c)
            if lid_bottom > 0:
                row &= ~chord(CX, cut_cy, CUT_A * a + grow, CUT_B * b + grow, yc)
        rows.append(row)
    return tuple(_grow(rows, grow))             # ...then back OUT, now rounded


def orientation_pattern():
    """An arrow pointing UP, and a bar down the robot's LEFT (your right)."""
    rows = []
    for y in range(H):
        row = span(W - 6, W)
        if 6 <= y < 40:
            row |= span(CX - (y - 6) * 0.7, CX + (y - 6) * 0.7)
        elif 40 <= y < 100:
            row |= span(CX - 5, CX + 5)
        rows.append(row)
    return rows


def span(lo, hi):
    """Bits for the pixels whose centres lie between lo and hi."""
    lo, hi = max(round(lo), 0), min(round(hi), W)
    return ((1 << (hi - lo)) - 1) << lo if hi > lo else 0


def chord(cx, cy, rx, ry, yc, n=2.0):
    """The run of pixels a superellipse |x/rx|^n + |y/ry|^n <= 1 covers on
    the row centred at yc. n = 2 is a plain ellipse; higher is squarer."""
    d = abs(yc - cy) / ry
    if d >= 1.0:
        return 0
    half = rx * (1.0 - d ** n) ** (1.0 / n)
    return span(cx - half, cx + half)


def _below_lid(yc, lid_y, k, c):
    """Pixels of row yc under the top lid, y = lid_y + k*u + c*u*u with
    u = x - CX: an arch (c > 0) tilted by k."""
    d = yc - lid_y
    if c < 1e-9:                                # LID_BEND = 0: a straight lid
        if abs(k) < 1e-6:
            return FULL if d >= 0 else 0
        return span(-1, CX + d / k) if k > 0 else span(CX + d / k, W + 1)
    disc = k * k + 4.0 * c * d
    if disc < 0:
        return 0
    root = math.sqrt(disc)
    return span(CX + (-k - root) / (2 * c), CX + (-k + root) / (2 * c))


def _grow(rows, steps):
    """Dilate by `steps` px, alternating a 3x3 square and a plus so the
    growth is an octagon -- round enough at this size. Pure bit shifts."""
    for i in range(steps):
        pad = [0, *rows, 0]
        if i % 2 == 0:
            rows = [pad[j] | pad[j + 1] | pad[j + 2] for j in range(H)]
            rows = [(m | m << 1 | m >> 1) & FULL for m in rows]
        else:
            rows = [(pad[j] | pad[j + 2] | m | m << 1 | m >> 1) & FULL
                    for j, m in enumerate(rows)]
    return rows


def _unit_disc(x, y):
    """Clamp a gaze to the unit circle, so diagonals don't reach further."""
    n = math.hypot(x, y)
    return (x / n, y / n) if n > 1.0 else (x, y)
