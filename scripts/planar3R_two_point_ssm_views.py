import argparse

import matplotlib.pyplot as plt
import numpy as np
from scripts.ssm_geometry import chart_pieces, is_duplicate_ssm_start as duplicate_start, wrap_to_pi

from scripts.helper_functions import forward_kinematics_3R, Jacobian_3R


L = [1, 1, 1]
STEP_SIZE = 0.01
MAX_SSM = 2
MAX_RANDOM_TRIALS = 80
MAX_TRACE_STEPS = 20000

POINT_1 = (0.5, 0.5)
POINT_2 = (1.5, 1.5)


def angular_distance(theta_a, theta_b):
    theta_a = np.asarray(theta_a).reshape(3)
    theta_b = np.asarray(theta_b).reshape(3)
    return np.linalg.norm(wrap_to_pi(theta_a - theta_b))


def refine_ik_configuration(q, x, y, tolerance=1e-8, max_steps=50, lengths=L):
    """Remove task-space drift from a sampled SSM configuration."""
    q = np.asarray(q, dtype=float).reshape(3, 1).copy()
    target = np.asarray([x, y], dtype=float).reshape(2, 1)
    for _ in range(max_steps):
        error = target - forward_kinematics_3R(q, lengths)
        if np.linalg.norm(error) <= tolerance:
            return wrap_to_pi(q).reshape(3)
        correction = np.linalg.pinv(Jacobian_3R(q, lengths)) @ error
        norm = np.linalg.norm(correction)
        if norm > 0.1:
            correction *= 0.1 / norm
        q = wrap_to_pi(q + correction)
    return None


def sample_ik(target, rng, lengths=L):
    """Select a feasible wrist radius, then solve both triangles analytically."""
    x, y = np.asarray(target).reshape(2)
    radius = np.hypot(x, y)
    a, b, c = lengths
    low = max(abs(a - b), abs(radius - c))
    high = min(a + b, radius + c)
    if low > high + 1e-12:
        return None
    wrist = rng.uniform(low, max(low, high))
    if radius == 0:
        heading = rng.uniform(-np.pi, np.pi)
    else:
        cosine = (radius**2 + c**2 - wrist**2) / (2 * radius * c)
        heading = np.arctan2(y, x) + rng.choice([-1, 1]) * np.arccos(np.clip(cosine, -1, 1))
    wx, wy = x - c * np.cos(heading), y - c * np.sin(heading)
    cosine = (wrist**2 - a**2 - b**2) / (2 * a * b)
    elbow = rng.choice([-1, 1]) * np.arccos(np.clip(cosine, -1, 1))
    shoulder = np.arctan2(wy, wx) - np.arctan2(b * np.sin(elbow), a + b * np.cos(elbow))
    q = np.array([shoulder, elbow, heading - shoulder - elbow])
    return wrap_to_pi(q).reshape(3, 1)


def solve_ik_dls(x_target, rng):
    """Compatibility entry point for the original planar IK sampler."""
    return sample_ik(x_target, rng)


def is_duplicate_ssm_start(theta, existing_ssms):
    return duplicate_start(np.asarray(theta).reshape(3), existing_ssms, tolerance=0.0005)


def trace_ssm(theta_start, x_target, lengths=L):
    """Trace a regular closed branch, projecting every predictor back to the goal."""
    x, y = np.asarray(x_target).reshape(2)
    q = refine_ik_configuration(theta_start, x, y, tolerance=1e-10, lengths=lengths)
    if q is None:
        return None
    points = [q]
    previous = None
    for _ in range(MAX_TRACE_STEPS):
        _, singular, directions = np.linalg.svd(Jacobian_3R(q[:, None], lengths))
        if singular[-1] < 1e-8:
            return None
        tangent = directions[-1]
        if previous is None:
            initial_tangent = tangent
        elif tangent @ previous < 0:
            tangent = -tangent
        step = min(STEP_SIZE, 0.3 * singular[-1] / max(lengths))
        corrected = refine_ik_configuration(q + step * tangent, x, y,
                                            tolerance=1e-10, lengths=lengths)
        if corrected is None or angular_distance(corrected, q) > 1.5 * step:
            return None
        points.append(corrected)
        if (len(points) > 5 and angular_distance(corrected, points[0]) < 0.8 * step
                and tangent @ initial_tangent > 0.5):
            points.append(points[0])
            return np.asarray(points)
        q, previous = corrected, tangent
    return None


def sample_branches(target, lengths, rng, attempts, max_branches):
    radius = np.linalg.norm(target)
    angle = np.arctan2(*target.ravel()[::-1])
    if abs(radius - sum(lengths)) <= 1e-12:
        return [np.array([[angle, 0., 0.]])]
    if lengths[0] == lengths[1] == lengths[2] and abs(radius - lengths[0]) <= 1e-12:
        # At the singular radius any pair of links can cancel. Each family
        # passes through rank-deficient intersections with the other two.
        t = np.linspace(-np.pi, np.pi, int(np.ceil(2 * np.pi * np.sqrt(2) / STEP_SIZE)) + 1)
        fixed = np.full_like(t, angle)
        folded = np.full_like(t, np.pi)
        return [wrap_to_pi(np.column_stack(columns)) for columns in
                [(fixed, t, folded), (t, folded, angle - t - np.pi), (t, angle - t, np.pi - angle + t)]]

    branches = []
    for _ in range(attempts):
        initial = sample_ik(target, rng, lengths)
        if initial is None or is_duplicate_ssm_start(initial, branches):
            continue
        branch = trace_ssm(initial, target, lengths)
        if branch is not None:
            branches.append(branch)
            if len(branches) >= max_branches:
                break
    return branches


def compute_ssms_for_target(x, y, seed=0):
    target = np.array([x, y], dtype=float).reshape((2, 1))
    if np.linalg.norm(target) > np.sum(L) + 1e-9:
        raise ValueError(f"Target ({x}, {y}) is outside the maximum reach {np.sum(L)}.")

    return sample_branches(target, L, np.random.default_rng(seed), MAX_RANDOM_TRIALS, MAX_SSM)


def plot_target_ssms(ax, ssms, target_label):
    for ssm in ssms:
        for piece in chart_pieces(ssm):
            ax.plot(*piece.T, color="black", linewidth=1.5)

    ax.set_title(target_label)
    ax.set_xlabel("theta 1 [rad]")
    ax.set_ylabel("theta 2 [rad]")
    ax.set_zlabel("theta 3 [rad]")
    ax.set_xlim(-np.pi, np.pi)
    ax.set_ylim(-np.pi, np.pi)
    ax.set_zlim(-np.pi, np.pi)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Compute and plot self-motion manifolds for two planar 3R workspace points."
    )
    parser.add_argument("--x1", type=float, default=POINT_1[0], help="x coordinate of workspace point 1")
    parser.add_argument("--y1", type=float, default=POINT_1[1], help="y coordinate of workspace point 1")
    parser.add_argument("--x2", type=float, default=POINT_2[0], help="x coordinate of workspace point 2")
    parser.add_argument("--y2", type=float, default=POINT_2[1], help="y coordinate of workspace point 2")
    parser.add_argument("--seed", type=int, default=0, help="random seed for IK initial guesses")
    return parser.parse_args()


def main():
    args = parse_args()
    targets = [(args.x1, args.y1), (args.x2, args.y2)]

    all_ssms = []
    for target_index, (x, y) in enumerate(targets):
        ssms = compute_ssms_for_target(x, y, seed=args.seed + target_index)
        all_ssms.append(ssms)
        print(f"target {target_index + 1}: ({x:.6f}, {y:.6f}) -> {len(ssms)} SSM branch(es)")
        for ssm_index, ssm in enumerate(ssms):
            print(f"  SSM {ssm_index + 1}: {len(ssm)} sampled configurations")

    fig = plt.figure(figsize=(13, 6))
    ax1 = fig.add_subplot(121, projection="3d")
    ax2 = fig.add_subplot(122, projection="3d")

    plot_target_ssms(ax1, all_ssms[0], f"Target 1: ({args.x1:.3f}, {args.y1:.3f})")
    plot_target_ssms(ax2, all_ssms[1], f"Target 2: ({args.x2:.3f}, {args.y2:.3f})")

    fig.suptitle("Planar 3R Self-Motion Manifolds")
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
