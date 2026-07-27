import math

# ik_solver.py is imported two different ways across this codebase: as a
# proper package submodule by the ROS2 gait nodes (`from .ik_solver import
# ...`), and as a bare, sys.path-hacked top-level module by the dev/factory
# scripts (`from ik_solver import ...`). Relative and bare imports aren't
# both valid in the same module at once, so try relative first and fall
# back to bare -- this keeps every existing call site working unchanged.
try:
    from .qbi_robot_parameters import BODY_LENGTH_MM, BODY_WIDTH_MM, HIP_LINK_MM, THIGH_MM, SHIN_MM
except ImportError:
    from qbi_robot_parameters import BODY_LENGTH_MM, BODY_WIDTH_MM, HIP_LINK_MM, THIGH_MM, SHIN_MM

# --- ROBOT DIMENSIONS (mm) -- see qbi_robot_parameters.py, the source of truth ---
L = BODY_LENGTH_MM   # Body Length -- not currently used below, kept for future whole-body work
W = BODY_WIDTH_MM    # Body Width -- not currently used below, kept for future whole-body work
L1 = HIP_LINK_MM     # Hip Link (Side offset)
L2 = THIGH_MM        # Thigh Length
L3 = SHIN_MM         # Shin Length

class QBiKinematics:
    def __init__(self):
        pass

    def solve_leg_ik(self, x, y, z, leg_index):
        """
        Calculates joint angles for a single leg.
        Inputs:
            x, y, z: Desired foot position relative to the HIP JOINT (not body center)
            leg_index: 0=FL, 1=FR, 2=RL, 3=RR (Used to invert left/right math)
        Returns:
            [theta1, theta2, theta3] in DEGREES
        """
        
        # 1. SIDEWAYS (Hip AA / Roll)
        # Determine if this is a right or left leg
        is_right_leg = (leg_index == 1 or leg_index == 3)
        
        # Calculate the hypotenuse in the Y-Z plane
        # (How far is the foot from the shoulder sideways?)
        yz_dist = math.sqrt(y**2 + z**2)
        
        # Prevent math errors if target is unreachable
        if yz_dist < L1:
            print("Target too close to body!")
            return [0.0, 0.0, 0.0]

        # Calculate Hip Roll (Theta 1)
        # This is simple trig: we want to reach sideways distance 'y' with link 'L1'
        # The rest of the leg (L2+L3) forms the other side of the triangle.
        
        # Angle to the foot vector
        phi_1 = math.atan2(y, -z)  # Note: -z because down is negative
        
        # Angle offset due to L1 being solid
        # If leg is vertical, L1 sticks out. We must rotate hip to compensate.
        try:
            phi_2 = math.acos(L1 / yz_dist)
        except ValueError:
            return [0.0, 0.0, 0.0] # Target out of reach
            
        if is_right_leg:
            theta1 = phi_1 + phi_2 - (math.pi / 2)
        else:
            theta1 = phi_1 - phi_2 + (math.pi / 2)


        # 2. LEG PLANE (Pitch / Thigh & Knee)
        # Now we look at the leg from the side.
        # We need to project the 3D point into the 2D plane of the bent leg.
        
        # The effective length of the leg in the Z-plane (minus the hip offset L1)
        z_eff = -math.sqrt(max(0, yz_dist**2 - L1**2))
        
        # Distance from Hip Pitch motor to Foot
        d = math.sqrt(x**2 + z_eff**2)
        
        # Law of Cosines for the Knee (Theta 3)
        # c^2 = a^2 + b^2 - 2ab cos(C)
        # d^2 = L2^2 + L3^2 - 2*L2*L3 * cos(180 - theta3)
        cos_theta3 = (L2**2 + L3**2 - d**2) / (2 * L2 * L3)
        
        # Clamp value to -1.0 to 1.0 to prevent math errors
        cos_theta3 = max(-1.0, min(1.0, cos_theta3))
        
        # The knee angle is the supplementary angle
        theta3_rad = math.acos(cos_theta3)
        theta3 = -(math.pi - theta3_rad) # Knee always bends backward
        

        # Law of Cosines for the Thigh (Theta 2)
        # We need the angle of the target vector (atan2) minus the angle inside the triangle
        phi_3 = math.atan2(-x, -z_eff) # Angle of the foot relative to hip
        
        # Angle inside the triangle (at the hip)
        cos_phi_4 = (L2**2 + d**2 - L3**2) / (2 * L2 * d)
        cos_phi_4 = max(-1.0, min(1.0, cos_phi_4))
        phi_4 = math.acos(cos_phi_4)
        
        theta2 = phi_3 - phi_4

        # Convert to Degrees
        deg1 = math.degrees(theta1)
        deg2 = math.degrees(theta2)
        deg3 = math.degrees(theta3)
        
        return [deg1, deg2, deg3]

# --- TEST CODE ---
if __name__ == "__main__":
    ik = QBiKinematics()
    
    # Test: Put foot directly under hip, 150mm down
    # Expect: Hip=0, Leg bends slightly
    print("Testing Stand Position (0, -42, -150):")
    angles = ik.solve_leg_ik(0, -42, -150, 0) # Test Front Left (0)
    print(f"Result: {angles}")
    print(f"  > Hip Roll: {angles[0]:.1f}")
    print(f"  > Thigh:    {angles[1]:.1f}")
    print(f"  > Knee:     {angles[2]:.1f}")