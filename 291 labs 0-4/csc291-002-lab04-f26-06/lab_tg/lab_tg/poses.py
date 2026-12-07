# Reference end-effector poses for trajectory testing.
# Each entry: (label, position, orientation)
#   position:    (x, y, z) in metres, expressed in the world frame
#   orientation: (qx, qy, qz, qw) quaternion
#
# Derived from forward kinematics so all positions are within the reachable
# workspace. Pass position and orientation directly to compute_ik():
#
#   from lab_tg.poses import POSES
#   p, q = POSES["near_home"]
#   qg = node.compute_ik(p, q, seed=qs)

POSES = {
    # Barely any joint motion from home. Good first test — confirms the
    # pipeline works before asking the arm to move meaningfully.
    "near_home": (
        (0.31, 0.00, 0.21),
        (0.0, 0.0, 0.0, 1.0),
    ),

    # Arm slightly pitched forward. Small, smooth motion across all joints.
    # Velocity plots should show gentle S-curves.
    "forward_mid": (
        (0.36, 0.00, 0.18),
        (0.0, 0.0, 0.0, 1.0),
    ),

    # Arm pulled in and high — elbow bent upward. Different posture from
    # forward_mid at similar height: joint2 and joint3 counteract each other.
    "close_high": (
        (0.22, 0.00, 0.28),
        (0.0, 0.0, 0.0, 1.0),
    ),

    # Extended forward and pitched down — arm nearly horizontal. Tests the
    # low end of the reachable z-range; close to the workspace boundary.
    "extended_low": (
        (0.38, 0.00, 0.11),
        (0.0, 0.0, 0.0, 1.0),
    ),

    # 30° right — joint1 must rotate; joints 2-4 similar to forward_mid.
    # Tests smoothness when the base joint carries most of the displacement.
    "side_right": (
        (0.31, 0.19, 0.18),
        (0.0, 0.0, 0.0, 1.0),
    ),

    # 30° left — mirror of side_right. Running side_right then side_left
    # back-to-back gives a horizontal sweep test.
    "side_left": (
        (0.31, -0.19, 0.18),
        (0.0, 0.0, 0.0, 1.0),
    ),

    # Large joint2 deflection (~1.5 rad from home). Most demanding of the
    # set — useful for checking velocity profiles over large displacements.
    "far_close": (
        (0.15, 0.00, 0.15),
        (0.0, 0.0, 0.0, 1.0),
    ),
}
