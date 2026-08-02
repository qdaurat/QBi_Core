"""
Quadruped gait generator. Produces foot trajectories for 4 legs at 50Hz.

Supports: trot (default), walk (slower), gallop patterns.
Handles differential steering (turn via stride asymmetry).
"""
import math
import time


class GaitEngine:
    """Generate smooth foot positions for quadruped locomotion."""

    def __init__(self):
        self.start_time = time.time()
        self.gait_type = 'trot'
        self.frequency = 0.8
        self.max_stride = 60.0
        self.max_turn = 45.0
        self.max_step_height = 25.0

        self.target_stride = 0.0
        self.current_stride = 0.0
        self.target_turn = 0.0
        self.current_turn = 0.0

        self.target_z = -150.0
        self.current_z = -150.0
        self.stand_z = -150.0
        self.sit_z = -70.0

        self.is_standing = False

    def set_gait_type(self, gait_type):
        """Change gait: 'trot', 'walk', 'gallop'."""
        if gait_type in ['trot', 'walk', 'gallop']:
            self.gait_type = gait_type
            if gait_type == 'walk':
                self.frequency = 0.5
            elif gait_type == 'gallop':
                self.frequency = 1.2
            else:
                self.frequency = 0.8

    def set_locomotion(self, stride_input, turn_input):
        """
        Set target stride and turn from controller input.
        stride_input: -1.0 to 1.0 (backward to forward)
        turn_input: -1.0 to 1.0 (left to right)
        """
        self.target_stride = stride_input * self.max_stride
        self.target_turn = turn_input * self.max_turn

    def set_stand(self, standing):
        """Toggle standing/sitting."""
        self.is_standing = standing
        self.target_z = self.stand_z if standing else self.sit_z

    def update(self):
        """
        Call at 50Hz. Returns dict of leg positions.
        """
        t = time.time() - self.start_time

        self.current_stride += (self.target_stride - self.current_stride) * 0.1
        self.current_turn += (self.target_turn - self.current_turn) * 0.1
        self.current_z += (self.target_z - self.current_z) * 0.05

        stride_left = self.current_stride - self.current_turn
        stride_right = self.current_stride + self.current_turn

        speed = abs(self.current_stride) + abs(self.current_turn)
        step_height = min(1.0, speed / 5.0) * self.max_step_height

        legs = {}
        if self.gait_type == 'trot':
            pair1_phase = 0.0
            pair2_phase = 0.5
        elif self.gait_type == 'walk':
            pair1_phase = 0.0
            pair2_phase = 0.33
        else:
            pair1_phase = 0.0
            pair2_phase = 0.25

        x_fl, z_fl = self._foot_position(
            t, pair1_phase, stride_left, step_height)
        x_fr, z_fr = self._foot_position(
            t, pair2_phase, stride_right, step_height)
        x_rl, z_rl = self._foot_position(
            t, pair2_phase, stride_left, step_height)
        x_rr, z_rr = self._foot_position(
            t, pair1_phase, stride_right, step_height)

        if not self.is_standing:
            z_fl = z_fr = z_rl = z_rr = self.current_z

        legs['fl'] = (x_fl, self.current_z, z_fl)
        legs['fr'] = (x_fr, self.current_z, z_fr)
        legs['rl'] = (x_rl, self.current_z, z_rl)
        legs['rr'] = (x_rr, self.current_z, z_rr)

        return legs

    def _foot_position(self, t, phase_offset, stride, step_height):
        """Compute 2D foot position (x, z) during swing/stance."""
        cycle = (t * self.frequency + phase_offset) % 1.0

        if cycle < 0.5:
            progress = cycle / 0.5
            z = math.sin(progress * math.pi) * step_height
            x = -(stride / 2.0) * math.cos(progress * math.pi)
        else:
            progress = (cycle - 0.5) / 0.5
            z = 0.0
            x = (stride / 2.0) - (stride * progress)

        return x, z
