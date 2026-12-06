"""A simple occupancy grid: what the lidar has seen of the room.

Every beam says two things: the cells it passed through are probably free,
and the cell it ended in is probably solid. Each cell keeps a running score
(log-odds), so a person walking through fades out again while walls build up.

There is NO odometry here. `pose` defaults to the origin, so this is a map of
the room from where the robot is standing, and it smears if the robot moves
without a real pose being passed in.
"""

import math

import cv2
import numpy as np

HIT, MISS = 0.9, -0.35       # log-odds added per scan (one wall hit outweighs ~3 misses)
LIMIT = 4.0                  # cap, so a cell can always change its mind
FREE_MARGIN_CELLS = 1        # stop clearing just short of the hit


class OccupancyMap:
    def __init__(self, size_m=16.0, cell_m=0.05):
        self.cell_m = cell_m
        self.cells = int(round(size_m / cell_m))
        self.size_m = self.cells * cell_m
        self.grid = np.zeros((self.cells, self.cells), dtype=np.float32)
        self._free = np.zeros_like(self.grid, dtype=bool)
        self.scans = 0

    def world_to_cell(self, x, y):
        """(row, col) of world points. Row grows towards -x (image up = forward)."""
        half = self.cells / 2
        return (np.floor(half - x / self.cell_m).astype(np.int32),
                np.floor(half - y / self.cell_m).astype(np.int32))

    def integrate(self, angles_rad, ranges_m, pose=(0.0, 0.0, 0.0)):
        """Add one scan taken from pose (x, y, yaw), all vectorised."""
        px, py, yaw = pose
        cos, sin = np.cos(angles_rad + yaw), np.sin(angles_rad + yaw)
        steps = np.maximum((ranges_m / self.cell_m).astype(np.int32)
                           - FREE_MARGIN_CELLS, 0)
        # Walk every beam at once: one flat array of "distance along the beam".
        beam = np.repeat(np.arange(len(steps)), steps)
        along = (np.arange(len(beam))
                 - np.repeat(np.cumsum(steps) - steps, steps)) * self.cell_m
        rows, cols = self.world_to_cell(px + along * cos[beam],
                                        py + along * sin[beam])
        self._free.fill(False)
        inside = self._inside(rows, cols)
        self._free[rows[inside], cols[inside]] = True

        hit_rows, hit_cols = self.world_to_cell(px + ranges_m * cos,
                                                py + ranges_m * sin)
        inside = self._inside(hit_rows, hit_cols)
        hit_rows, hit_cols = hit_rows[inside], hit_cols[inside]
        self._free[hit_rows, hit_cols] = False     # a hit beats a pass-through

        self.grid[self._free] += MISS
        self.grid[hit_rows, hit_cols] += HIT
        np.clip(self.grid, -LIMIT, LIMIT, out=self.grid)
        self.scans += 1

    def _inside(self, rows, cols):
        return (rows >= 0) & (rows < self.cells) & (cols >= 0) & (cols < self.cells)

    def render(self, scan=None, size_px=480, ring_m=2.0, label=None):
        """BGR image: forward is up, the robot's left is left of the image."""
        gray = np.interp(self.grid, (-LIMIT, 0.0, LIMIT), (235, 128, 0))
        image = cv2.cvtColor(gray.astype(np.uint8), cv2.COLOR_GRAY2BGR)
        image = cv2.resize(image, (size_px, size_px),
                           interpolation=cv2.INTER_NEAREST)
        scale = size_px / self.size_m
        centre = size_px // 2
        for ring in range(1, int(self.size_m / 2 / ring_m) + 1):
            radius = int(ring * ring_m * scale)
            cv2.circle(image, (centre, centre), radius, (170, 150, 110), 1,
                       cv2.LINE_AA)
            cv2.putText(image, f"{ring * ring_m:g}m", (centre + 3, centre - radius + 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (150, 120, 70), 1, cv2.LINE_AA)
        if scan is not None and len(scan.ranges_m):
            x, y = scan.points().T
            px = (centre - y * scale).astype(np.int32)
            py = (centre - x * scale).astype(np.int32)
            ok = (px >= 0) & (px < size_px) & (py >= 0) & (py < size_px)
            image[py[ok], px[ok]] = (40, 60, 240)      # this revolution, in red
        tip = (centre, centre - int(0.35 * scale))
        cv2.arrowedLine(image, (centre, centre), tip, (30, 170, 30), 2,
                        cv2.LINE_AA, tipLength=0.35)
        if label:
            cv2.putText(image, label, (8, size_px - 8), cv2.FONT_HERSHEY_SIMPLEX,
                        0.42, (20, 20, 20), 1, cv2.LINE_AA)
        return image

    def known_fraction(self):
        """Share of the grid the lidar has an opinion about."""
        return float(np.mean(np.abs(self.grid) > 0.5))

    def occupied_cells(self):
        return int(np.count_nonzero(self.grid > math.log(3.0)))
