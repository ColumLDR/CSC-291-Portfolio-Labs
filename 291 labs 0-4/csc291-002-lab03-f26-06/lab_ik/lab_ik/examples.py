#!/usr/bin/env python3
"""
examples.py -- reference input/output pairs for the OMX Follower IK lab.

Two purposes:
  1. FK CHECKS: known (joint angles -> tool position) pairs, so you can confirm
     your FK is correct.  (3D coordinates are hard to eyeball, so check numbers.)
  2. SEED DEMOS: show that the initial seed decides WHICH solution Newton's
     method finds and how FAST it converges.

Run:  ros2 run lab_ik examples      (or)     python3 -m lab_ik.examples
"""

import os
import contextlib

import numpy as np
import rclpy
from geometry_msgs.msg import Pose

from .nik import NIK


def make_pose(x, y, z):
    p = Pose()
    p.position.x, p.position.y, p.position.z = float(x), float(y), float(z)
    return p


def plot_convergence(histories, labels=None, path="nik_convergence.png", e_thr=1e-3):
    """Plot ||e|| vs. iteration for one or more solves.

    histories: a single err_history (list of ||e||) or a list of them.
    Uses a LOG y-axis so Newton's method's fast error drop shows as a steep line.
    Saves a PNG (works headless) and also shows a window if a display is present.
    """
    try:
        import matplotlib
        if not os.environ.get("DISPLAY"):
            matplotlib.use("Agg")   # headless: save to file only
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skipping convergence plot "
              "(pip install matplotlib).")
        return

    if np.isscalar(histories[0]):   # a single history was passed
        histories = [histories]

    fig, ax = plt.subplots(figsize=(7, 5))
    for i, h in enumerate(histories):
        label = labels[i] if labels else f"run {i + 1}"
        ax.semilogy(range(len(h)), h, marker="o", markersize=3, label=label)
    ax.axhline(e_thr, color="k", linestyle="--", linewidth=1, label=f"tol = {e_thr:g} m")
    ax.set_xlabel("iteration")
    ax.set_ylabel("position error  ||e||  (m, log scale)")
    ax.set_title("Newton's method IK convergence")
    ax.grid(True, which="both", linestyle=":", alpha=0.6)
    ax.legend()
    fig.tight_layout()

    out = os.path.abspath(path)
    fig.savefig(out, dpi=120)
    print(f"\nconvergence plot saved to {out}")
    if os.environ.get("DISPLAY"):
        plt.show()
    plt.close(fig)


@contextlib.contextmanager
def quiet():
    """Silence the node's per-solve prints so the tables stay readable."""
    with open(os.devnull, "w") as devnull, contextlib.redirect_stdout(devnull):
        yield


def solve(node, target_xyz, seed):
    """Solve IK for target_xyz from a given seed; return (q, iterations)."""
    node.pose_desired = make_pose(*target_xyz)
    with quiet():
        q = node.newtons(q_seed=seed)
    iters = len(node.err_history) - 1
    return q, iters


# Known joint configs -> tool positions.  Verify your FK against these.
FK_CHECKS = [
    ("all zeros",     [0.00, 0.00,  0.00, 0.00, 0.00]),
    ("shoulder bent", [0.00, 0.60,  0.00, 0.00, 0.00]),
    ("mixed A",       [0.50, 0.30, -0.40, 0.20, 0.10]),
    ("mixed B",       [-0.70, 0.90, -1.20, 0.60, 0.00]),
]

# A single target reached by a config we know, so we can show several seeds all
# reaching it via DIFFERENT joint solutions.
SEED_DEMO_GEN_CONFIG = np.array([0.40, 0.60, -0.80, 0.30, 0.00])
SEED_DEMO_SEEDS = {
    "seed = zeros":         [0.0, 0.0, 0.0, 0.0, 0.0],
    "seed = near gen":      [0.4, 0.6, -0.8, 0.3, 0.0],
    "seed = elbow-up":      [0.4, 1.3, -2.0, 0.7, 0.0],
}


def main(args=None):
    # For in-class variety (different random starts / plot every run), comment
    # out the line below:
    np.random.seed(0)  # make the "random start" example reproducible
    rclpy.init()
    with quiet():
        node = NIK(pose_desired=make_pose(0.2, 0.0, 0.15))  # ctor solves once; ignore

    # ---- 1. FK checks -------------------------------------------------------
    print("\n" + "=" * 74)
    print("FK CHECKS  --  put these joint angles into FK(q); confirm the position")
    print("=" * 74)
    print(f"{'name':<16}{'q = [j1 j2 j3 j4 j5] (rad)':<34}{'FK position [x y z] (m)'}")
    for name, q in FK_CHECKS:
        p = node.FK(np.array(q))
        print(f"{name:<16}{str(np.round(q, 3)):<34}{np.round(p, 5)}")

    # ---- 2. Seed selects the solution (redundant arm) -----------------------
    target = node.FK(SEED_DEMO_GEN_CONFIG)
    print("\n" + "=" * 74)
    print(f"SEED SELECTS THE SOLUTION  --  target = {np.round(target, 5)} m")
    print("Every seed reaches the same point, but with a DIFFERENT arm config.")
    print("=" * 74)
    print(f"{'seed':<20}{'solution q (rad)':<40}{'iters':<7}{'FK(q) err (m)'}")
    for name, seed in SEED_DEMO_SEEDS.items():
        q, iters = solve(node, target, seed)
        err = np.linalg.norm(target - node.FK(q))
        print(f"{name:<20}{str(np.round(q, 3)):<40}{iters:<7}{err:.1e}")

    # ---- 3. Seed speeds up convergence --------------------------------------
    print("\n" + "=" * 74)
    print("SEED AFFECTS SPEED  --  same target, good seed vs. random starts")
    print("=" * 74)
    histories, labels = [], []

    good_seed = SEED_DEMO_GEN_CONFIG + np.array([0.15, 0.15, 0.15, 0.15, 0.0])
    q, iters = solve(node, target, good_seed)
    histories.append(list(node.err_history))
    labels.append(f"good seed ({iters} it)")
    print(f"good seed (near solution):   {iters} iterations")

    rand_iters = []
    for k in range(3):
        _, it = solve(node, target, None)   # None -> random start
        histories.append(list(node.err_history))
        labels.append(f"random {k + 1} ({it} it)")
        rand_iters.append(it)
    print(f"random starts (3 tries):     {rand_iters} iterations")

    # ---- 4. Convergence plot (the exercise artifact) ------------------------
    plot_convergence(histories, labels)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
