"""
Native Python QBi controller (non-ROS2, but ROS2-bridge ready).
Runs at 50Hz with joystick input, gait engine, IMU feedback.
"""
import sys
import time
import signal

from .joystick_handler import JoystickHandler
from .gait_engine import GaitEngine
from .imu_driver import IMUDriver

sys.path.insert(0, '/home/qdaurat/Documents/repos/QBi_Core/src/qbi_hardware')
from qbi_hardware.ik_solver import QBiKinematics
from qbi_hardware import qbi_robot_parameters as params


class NativeQBiController:
    """Main controller orchestrating joystick, gait, IMU, and IK."""

    def __init__(self, use_imu=True, use_hardware=False):
        self.joystick = JoystickHandler()
        self.gait = GaitEngine()
        self.imu = IMUDriver() if use_imu else None
        self.ik = QBiKinematics()
        self.use_hardware = use_hardware

        self.calib_offsets = params.CALIB_OFFSETS
        self.motor_dirs = params.MOTOR_DIRS
        self.servo_ids = params.SERVO_IDS

        self.running = False
        self.frame_count = 0

        if use_hardware:
            try:
                from qbi_hardware.Feetech import FeetechQBi
                self.hw_driver = FeetechQBi(
                    port=params.SERIAL_PORT,
                    baud=params.BAUD_RATE,
                    servo_ids=params.SERVO_IDS
                )
                self.hw_driver.open()
                print("Hardware driver initialized")
            except Exception as e:
                print(f"Hardware init failed: {e}")
                self.use_hardware = False

        signal.signal(signal.SIGINT, self._sigint_handler)

    def _sigint_handler(self, sig, frame):
        """Graceful shutdown on Ctrl+C."""
        print("\nShutting down...")
        self.stop()
        sys.exit(0)

    def start(self):
        """Start all subsystems."""
        self.joystick.start()
        if self.imu:
            self.imu.start()
        self.running = True
        print("Native QBi Controller started at 50Hz")

    def stop(self):
        """Stop all subsystems."""
        self.running = False
        self.joystick.stop()
        if self.imu:
            self.imu.stop()
        if self.use_hardware:
            try:
                self.hw_driver.close()
            except:
                pass

    def run(self):
        """Main 50Hz control loop."""
        self.start()
        dt = 0.02
        last_time = time.time()

        print("\n=== Controller Running ===")
        print("Left Stick: Forward/Backward")
        print("Right Stick: Turn Left/Right")
        print("X Button: Stand/Sit")
        print("Square: Trot  Triangle: Walk  Circle: Gallop")
        print("Ctrl+C to exit\n")

        try:
            while self.running:
                loop_start = time.time()

                joy_state = self.joystick.get_state()
                imu_state = self.imu.get_state() if self.imu else {}

                self._process_joystick_input(joy_state)
                self._update_gait()
                self._apply_imu_feedback(imu_state)

                joint_commands = self._compute_joint_commands()
                self._send_commands(joint_commands)

                self._log_state(joy_state, imu_state, joint_commands)

                loop_time = time.time() - loop_start
                sleep_time = max(0, dt - loop_time)
                time.sleep(sleep_time)

                self.frame_count += 1

        except KeyboardInterrupt:
            pass
        finally:
            self.stop()

    def _process_joystick_input(self, joy_state):
        """Extract controls from joystick and update gait engine."""
        stride = joy_state['left_stick_y']
        turn = joy_state['right_stick_x']

        self.gait.set_locomotion(stride, turn)

        if joy_state['button_x'] and not getattr(self, '_last_x_pressed', False):
            self.gait.set_stand(not self.gait.is_standing)

        if joy_state['button_square']:
            self.gait.set_gait_type('trot')
        elif joy_state['button_triangle']:
            self.gait.set_gait_type('walk')
        elif joy_state['button_circle']:
            self.gait.set_gait_type('gallop')

        self._last_x_pressed = joy_state['button_x']

    def _update_gait(self):
        """Update gait engine (produces foot positions in leg frame)."""
        self.legs = self.gait.update()

    def _apply_imu_feedback(self, imu_state):
        """
        Adapt gait based on IMU pitch/roll (future: balance correction).
        For now, just log it.
        """
        if not imu_state:
            return

        pitch = imu_state.get('pitch', 0.0)
        roll = imu_state.get('roll', 0.0)

    def _compute_joint_commands(self):
        """
        Convert leg foot positions to joint angles via IK.
        Returns list of 12 joint angles in degrees.
        """
        commands = []

        leg_order = [('fl', 0), ('fr', 1), ('rl', 2), ('rr', 3)]
        for leg_name, leg_idx in leg_order:
            x, y, z = self.legs[leg_name]

            angles = self.ik.solve(x, y, z, leg_idx)
            if angles:
                theta1, theta2, theta3 = angles
                commands.extend([theta1, theta2, theta3])

        return commands

    def _send_commands(self, commands):
        """Send joint commands to hardware or file."""
        if self.use_hardware and len(commands) == 12:
            try:
                targets_steps = []
                for i, deg in enumerate(commands):
                    lo, hi = params.safe_range_deg(i)
                    clamped_deg = max(lo, min(hi, deg))
                    corrected_deg = (clamped_deg * self.motor_dirs[i]) + self.calib_offsets[i]
                    steps = 2048 + int(corrected_deg * (4096 / 360.0))
                    targets_steps.append(steps)

                self.hw_driver.sync_write_positions(self.servo_ids, targets_steps)
            except Exception as e:
                print(f"Hardware write error: {e}")

    def _log_state(self, joy_state, imu_state, commands):
        """Periodic logging (every N frames)."""
        if self.frame_count % 50 == 0:
            print(f"[{self.frame_count:06d}] "
                  f"Stride: {self.gait.current_stride:6.1f}  "
                  f"Turn: {self.gait.current_turn:6.1f}  "
                  f"Z: {self.gait.current_z:7.1f}  "
                  f"Stand: {self.gait.is_standing}  "
                  f"Gait: {self.gait.gait_type}")

            if imu_state:
                print(f"         "
                      f"IMU Roll: {imu_state.get('roll', 0):6.1f}  "
                      f"Pitch: {imu_state.get('pitch', 0):6.1f}  "
                      f"Yaw: {imu_state.get('yaw', 0):6.1f}")
