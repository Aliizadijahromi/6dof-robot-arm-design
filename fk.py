"""
Forward kinematics of a 6-DoF robot arm (wood-cutting robot).

Question it answers: if we know the angle of every joint,
where is the tip of the cutting tool?
"""
import numpy as np

# DH table of our robot: one row per joint -> (d [m], a [m], alpha [deg])
# The joint angle theta is not in the table: it changes when the robot moves.
DH_TABLE = [
    # d      a     alpha
    (0.30, 0.00,  90),   # J1 base:     base column is 0.30 m tall
    (0.00, 0.40,   0),   # J2 shoulder: upper arm is 0.40 m long
    (0.00, 0.00, -90),   # J3 elbow
    (0.40, 0.00, -90),   # J4 wrist:    elbow -> wrist centre = 0.40 m (forearm 0.35 + wrist yoke 0.05)
    (0.00, 0.00,  90),   # J5 wrist
    (0.10, 0.00,   0),   # J6 wrist:    cutting tool is 0.10 m long
]


def dh_transform(theta, d, a, alpha):
    """4x4 matrix that moves us from one joint's frame to the next one.

    It does 4 simple moves in a row:
    rotate theta around z, go d along z, go a along x, rotate alpha around x.
    """
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0,   sa,       ca,      d],
        [0,   0,        0,       1],
    ])


def forward_kinematics(joint_angles_deg):
    """Joint angles (degrees) -> 4x4 pose of the tool tip.

    We multiply the 6 joint matrices one after another, from the base to the tool.
    """
    pose = np.eye(4)  # start at the base
    for theta_deg, (d, a, alpha_deg) in zip(joint_angles_deg, DH_TABLE):
        pose = pose @ dh_transform(np.radians(theta_deg), d, a, np.radians(alpha_deg))
    return pose


def show(joint_angles_deg):
    pose = forward_kinematics(joint_angles_deg)
    x, y, z = pose[:3, 3]  # the last column holds the position
    print(f"Joint angles {joint_angles_deg} deg")
    print(f"  -> tool tip at x={x:.3f} m, y={y:.3f} m, z={z:.3f} m\n")


if __name__ == "__main__":
    # Test 1: all angles zero. Expected by hand: x = 0.40, y = 0, z = 0.30 + 0.40 + 0.10 = 0.80
    show([0, 0, 0, 0, 0, 0])

    # Test 2: turn only the base (J1) by 90 deg. The robot faces sideways,
    # so the tip should move from x = 0.40 to y = 0.40, with the same height.
    show([90, 0, 0, 0, 0, 0])

    # Test 3: lift the upper arm (J2) by 90 deg so it points straight up.
    # Everything is stacked vertically: z = 0.30 + 0.40 = 0.70 at the elbow,
    # then the forearm, wrist and tool now point backwards (-x) by 0.40 + 0.10 = 0.50.
    show([0, 90, 0, 0, 0, 0])
