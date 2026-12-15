"""
Inverse kinematics of the 6-DoF robot arm (wood-cutting robot).

Question it answers: if we want the cutting tool at a given position and
pointing in a given direction, what angle must every joint have?

The arm has a spherical wrist: the axes of J4, J5 and J6 meet in one point
(the wrist centre). This splits the problem into two small ones:
  1. Position: J1, J2, J3 place the wrist centre (like a 2-link planar arm on a turntable).
  2. Orientation: J4, J5, J6 turn the tool, like the 3 rotations of a Z-Y-Z gimbal.
There are up to 8 answers (shoulder front/back x elbow up/down x wrist flip).
"""
import numpy as np

from fk import DH_TABLE, dh_transform, forward_kinematics

D1 = DH_TABLE[0][0]   # base column height        0.30 m
A2 = DH_TABLE[1][1]   # upper arm length           0.40 m
D4 = DH_TABLE[3][0]   # elbow -> wrist centre      0.40 m
D6 = DH_TABLE[5][0]   # wrist centre -> tool tip   0.10 m

# Joint limits in degrees, the same as in arm.urdf (radians there)
JOINT_LIMITS_DEG = [
    (-180, 180),   # J1
    (-90, 149),    # J2  (-1.57 .. 2.6 rad)
    (-149, 149),   # J3  (-2.6 .. 2.6 rad)
    (-180, 180),   # J4
    (-114, 114),   # J5  (-2.0 .. 2.0 rad)
    (-180, 180),   # J6
]


def wrap(angle):
    """Bring an angle (radians) into -pi .. pi."""
    return (angle + np.pi) % (2 * np.pi) - np.pi


def rotation_0_to_3(q1, q2, q3):
    """Orientation of the frame after J3 (the first three DH matrices)."""
    pose = np.eye(4)
    for theta, (d, a, alpha_deg) in zip((q1, q2, q3), DH_TABLE[:3]):
        pose = pose @ dh_transform(theta, d, a, np.radians(alpha_deg))
    return pose[:3, :3]


def inverse_kinematics(target_pose):
    """4x4 target pose of the tool tip -> list of joint-angle solutions (degrees).

    Every solution returned is inside the joint limits. An empty list means
    the target is out of reach.
    """
    position = target_pose[:3, 3]
    rotation = target_pose[:3, :3]

    # Step 1: wrist centre = tool tip moved back along the tool axis (z) by the tool length
    wx, wy, wz = position - D6 * rotation[:, 2]

    solutions = []
    for shoulder in (+1, -1):                     # robot faces the target, or reaches back over itself
        q1 = np.arctan2(wy, wx) if shoulder > 0 else np.arctan2(-wy, -wx)
        r = shoulder * np.hypot(wx, wy)           # horizontal distance in the arm's plane
        s = wz - D1                               # height above the shoulder axis

        # Step 2: the arm is now a 2-link planar arm (upper arm A2, forearm D4).
        # With J3 = 0 the forearm stands at 90 deg to the upper arm, hence the -sin(q3).
        # Law of cosines: r^2 + s^2 = A2^2 + D4^2 - 2*A2*D4*sin(q3)
        k = (A2**2 + D4**2 - r**2 - s**2) / (2 * A2 * D4)
        if abs(k) > 1:
            continue                              # wrist centre is too far or too close
        for elbow in (+1, -1):                    # elbow up / elbow down
            q3 = np.arctan2(k, elbow * np.sqrt(1 - k**2))
            q2 = np.arctan2(s, r) - np.arctan2(D4 * np.cos(q3), A2 - D4 * np.sin(q3))

            # Step 3: what rotation is left for the wrist?
            r36 = rotation_0_to_3(q1, q2, q3).T @ rotation
            # For our DH table r36 is a Z-Y-Z rotation:
            #   r36[2,2] = cos(q5), r36[0,2] = cos(q4) sin(q5), r36[1,2] = sin(q4) sin(q5)
            #   r36[2,0] = -sin(q5) cos(q6), r36[2,1] = sin(q5) sin(q6)
            s5 = np.hypot(r36[0, 2], r36[1, 2])
            for flip in (+1, -1):
                if s5 < 1e-9:
                    # Singular: J4 and J6 are in line, only their sum matters. Keep J4 = 0.
                    q4, q5 = 0.0, 0.0 if r36[2, 2] > 0 else np.pi
                    q6 = np.arctan2(r36[1, 0], r36[0, 0]) * (1 if r36[2, 2] > 0 else -1)
                    if flip < 0:
                        continue                  # the flipped wrist is the same pose here
                else:
                    q5 = np.arctan2(flip * s5, r36[2, 2])
                    q4 = np.arctan2(flip * r36[1, 2], flip * r36[0, 2])
                    q6 = np.arctan2(flip * r36[2, 1], -flip * r36[2, 0])

                angles = np.degrees([wrap(q) for q in (q1, q2, q3, q4, q5, q6)])
                if all(lo - 1e-6 <= q <= hi + 1e-6 for q, (lo, hi) in zip(angles, JOINT_LIMITS_DEG)):
                    solutions.append(angles)
    return solutions


def pose_error(pose_a, pose_b):
    """Position error [m] and orientation error [deg] between two poses."""
    dp = np.linalg.norm(pose_a[:3, 3] - pose_b[:3, 3])
    cos_angle = (np.trace(pose_a[:3, :3].T @ pose_b[:3, :3]) - 1) / 2
    return dp, np.degrees(np.arccos(np.clip(cos_angle, -1, 1)))


if __name__ == "__main__":
    # Test 1: round trip on the hand-checked poses from fk.py and a few general ones.
    # FK gives a target, IK must find (among its answers) angles that give the same pose back.
    for angles in ([0, 0, 0, 0, 30, 0], [90, 0, 0, 0, 30, 0], [0, 90, 0, 0, 30, 0],
                   [30, 45, -60, 20, 50, -10], [-120, 10, 80, -90, -40, 170]):
        target = forward_kinematics(angles)
        sols = inverse_kinematics(target)
        x, y, z = target[:3, 3]
        print(f"Target from {angles} deg -> tip at ({x:.3f}, {y:.3f}, {z:.3f}) m")
        print(f"  {len(sols)} solutions found")
        for sol in sols:
            dp, dr = pose_error(forward_kinematics(sol), target)
            print(f"  {np.round(sol, 2)}  error {dp * 1000:.4f} mm, {dr:.4f} deg")
        print()

    # Test 2: a target out of reach (2 m away) must give no solution.
    far = np.eye(4)
    far[:3, 3] = [2.0, 0.0, 0.3]
    print(f"Out-of-reach target at x = 2 m -> {len(inverse_kinematics(far))} solutions (expected 0)\n")

    # Test 3: 10 000 random joint sets inside the limits. Every target must be solved,
    # and every solution must reproduce the target pose.
    rng = np.random.default_rng(0)
    worst_mm, worst_deg, unsolved = 0.0, 0.0, 0
    for _ in range(10_000):
        angles = [rng.uniform(lo, hi) for lo, hi in JOINT_LIMITS_DEG]
        target = forward_kinematics(angles)
        sols = inverse_kinematics(target)
        if not sols:
            unsolved += 1
        for sol in sols:
            dp, dr = pose_error(forward_kinematics(sol), target)
            worst_mm, worst_deg = max(worst_mm, dp * 1000), max(worst_deg, dr)
    print(f"Random test: {unsolved} of 10000 targets unsolved, "
          f"worst error {worst_mm:.2e} mm and {worst_deg:.2e} deg")
