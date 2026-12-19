"""Periodic projections of ordered, continuously sampled SSM branches."""

import numpy as np

SSM_DUPLICATE_TOLERANCE = 0.005


def wrap_to_pi(theta):
    return (theta + np.pi) % (2 * np.pi) - np.pi


def chart_pieces(ssm):
    cuts = np.flatnonzero(np.any(np.abs(np.diff(ssm, axis=0)) > np.pi, axis=1)) + 1
    return np.split(ssm, cuts)


def periodic_bounds(lo, hi):
    """Encode a seam crossing by lower > upper, preserving full turns."""
    if hi - lo >= 2 * np.pi - 1e-12:
        return -np.pi, np.pi
    if -np.pi <= lo <= hi <= np.pi:
        return lo, hi
    start = wrap_to_pi(lo)
    end = start + (hi - lo)
    return start, end if end <= np.pi else end - 2 * np.pi


def projection_intervals(lo, hi):
    if lo <= hi:
        return [[lo, hi]]
    return [[-np.pi, hi], [lo, np.pi]]


def branch_bounding_box(ssm):
    """Each column of the trace is sampled with angular steps below pi."""
    continuous = np.unwrap(ssm, axis=0)
    return np.array([periodic_bounds(lo, hi) for lo, hi in
                     zip(continuous.min(axis=0), continuous.max(axis=0))])


def in_projection(value, bounds):
    lo, hi = bounds
    if lo <= hi:
        return lo <= value <= hi
    return value >= lo or value <= hi


def is_duplicate_ssm_start(q, branches, tolerance=SSM_DUPLICATE_TOLERANCE):
    """Compare with periodic trace segments, not a wide ball around vertices.

    The tolerance is numerical, not a proof that two nearby traces are connected.
    Segment projection avoids inflating the tolerance to cover sample spacing.
    """
    for branch in branches:
        branch = np.asarray(branch)
        if len(branch) == 1:
            if np.linalg.norm(wrap_to_pi(np.asarray(q)-branch[0])) <= tolerance:
                return True
            continue
        edges = wrap_to_pi(np.diff(branch, axis=0))
        delta = wrap_to_pi(np.asarray(q)-branch[:-1])
        squared = np.einsum("ij,ij->i", edges, edges)
        fractions = np.clip(np.einsum("ij,ij->i", delta, edges)/np.maximum(squared, 1e-24), 0, 1)
        distances = np.linalg.norm(wrap_to_pi(delta-fractions[:, None]*edges), axis=1)
        if np.min(distances) <= tolerance:
            return True
    return False
