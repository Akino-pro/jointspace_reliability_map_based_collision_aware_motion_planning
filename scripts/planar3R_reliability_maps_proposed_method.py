import time

import numpy as np
from matplotlib import patches
from matplotlib.patches import Wedge
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from scripts.planar3R_two_point_ssm_views import sample_branches
from scripts.ssm_geometry import branch_bounding_box, periodic_bounds, projection_intervals
import matplotlib.pyplot as plt

from scripts.helper_functions import normalize_and_map_colors, sorted_indices, \
    reliability_computation

ssm_finding_num = 20
max_ssm = 2
sample_num = 128


#joint reliabilities
r1 = 0.9
r2 = 0.9
r3 = 0.9 #0.5


r1=2.0/3.0
r2=2.0/3.0
r3=2.0/3.0


#3r global rcmax parameters
#L=[1.4730585535218415, 0.0012204516043387876, 1.5257209948738197]
#CA=[[-2.923316619542279, 2.923316619542279], [-2.259564909688944, 2.472685303382877], [-0.19861917260970885, 2.273666386265002]]

#3r global ftwmax parameters
#L=[0.5,1.25,1.25]
#CA=[[-np.pi, np.pi], [-53.1301*np.pi/180.0, 126.8698*np.pi/180.0], [106.0602*np.pi/180.0, 106.2602*np.pi/180.0]]

#3r local ftwmax parameters
#L=[1, 1, 1]
#CA=[[-18.21*np.pi/180.0,18.21*np.pi/180.0], [-111.34*np.pi/180.0, 111.34*np.pi/180.0], [-111.34*np.pi/180.0, 111.34*np.pi/180.0]]


#3r local rcmax parameters
#L=[1, 1, 1]
#CA=[[-3.10567309825358, 3.10567309825358], [-2.2823870365553507, 2.723116465162326], [-0.38499180251357207, 0.49457526971108656]]



L=[0.4454,0.3143,0.2553]
CA=[(-180 * np.pi / 180, 180 * np.pi / 180), (-147.8* np.pi / 180, 147.8 * np.pi / 180),(-120.3 * np.pi / 180, 120.3 * np.pi / 180)]


#CA=[[-0.28571601349497305, 0.28571601349497305], [-1.3124126752173293, 1.1709575531137366], [-1.9488681870803908, 1.9485564228143248]]  #ftwmax
#CA=[[-3.0956884245183267, 3.0956884245183267], [-0.3125298209691351, 1.3513169007407377], [-0.5259633111766422, 1.6359794608628453]]#rcmax






C_dot_A = CA.copy()
C_dot_A[0] = (-np.pi, np.pi)



cr_list = reliability_computation(r1, r2, r3)
#print(cr_list)
indices = sorted_indices(cr_list)
cr_list.append(r1*r2*r3/(r1 * r2 + r1 * r3 + r2 * r3 - 2 * r1 * r2 * r3))
print(cr_list)
print(indices)



def ik_2r_single(x, y, L1, L2, base=(0.0, 0.0)):
    """
    Inverse kinematics for a 2R planar robot with arbitrary base point.
    Returns a single solution in radians.

    Args:
        x, y       : target end-effector coordinates (global frame)
        L1, L2     : link lengths
        prev_angle : previous known joint angle (radians)
        joint_index: 1 for joint1, 2 for joint2 (which joint is known)
        base       : (x0, y0) base coordinates of the robot in global frame

    Returns:
        (theta1, theta2) in radians
    """
    # Shift target into base-centered frame
    x0, y0 = base
    X = x - x0
    Y = y - y0

    r = np.hypot(X, Y)
    if r > L1 + L2:
        print('too far')
        raise ValueError("Target out of reach")
    if r < abs(L1 - L2):
        print('too close')
        raise ValueError("Target out of reach")

    # cos(theta2), clamp for safety
    c2 = (X*X + Y*Y - L1*L1 - L2*L2) / (2*L1*L2)
    c2 = np.clip(c2, -1.0, 1.0)

    # elbow up and down
    s2_pos = np.sqrt(1.0 - c2*c2)
    s2_neg = -s2_pos

    def solve(s2):
        th2 = np.arctan2(s2, c2)
        th1 = np.arctan2(Y, X) - np.arctan2(L2*s2, L1 + L2*c2)
        return th1, th2

    sol_up = solve(s2_pos)
    sol_dn = solve(s2_neg)

    return sol_up, sol_dn


def union_ranges(ranges):
    """
    Computes the union of a list of ranges, with special handling for ranges that wrap around
    [-π, π]. If such ranges are detected, they are replaced by modified ranges.

    Parameters:
        ranges (list of tuples): List of ranges, where each range is represented as (a, b).

    Returns:
        list of tuples: The merged union of ranges as a list of non-overlapping ranges.
    """
    if not ranges:
        return []

    # Optional: Validate input ranges
    for a, b in ranges:
        if a > b:
            raise ValueError(f"Invalid range: ({a}, {b}). Start must be <= end.")

    # Sort the ranges by their starting point (and by end if start points are the same)
    ranges = sorted(ranges, key=lambda x: (x[0], x[1]))

    # Initialize the merged ranges with the first range
    merged = [ranges[0]]

    for current in ranges[1:]:
        last = merged[-1]

        # If the current range overlaps or touches the last merged range, merge them
        if current[0] <= last[1]:  # Overlap or adjacent
            merged[-1] = [last[0], max(last[1], current[1])]
        else:
            # No overlap, add the current range as a new entry
            merged.append(current)
    return merged


def base_rotation_ranges(projection, limits):
    """Rotations for which the shifted projection covers the entire J1 interval."""
    parts = union_ranges(projection)
    if not parts:
        return []
    if parts[0][0] == -np.pi and parts[-1][1] == np.pi:
        if len(parts) == 1:
            return [[-np.pi, np.pi]]
        parts = parts[1:-1] + [[parts[-1][0], parts[0][1] + 2 * np.pi]]
    lower, upper = limits
    shifts = []
    for lo, hi in parts:
        if upper - hi <= lower - lo:
            shifts.extend(projection_intervals(*periodic_bounds(upper - hi, lower - lo)))
    return union_ranges(shifts)


def compute_beta_range(x, y, L, CA):
    """Return FTW, seven recovery sets plus nominal, zero-rotation flags and samples."""
    target = np.array([[x], [y]], dtype=float)
    branches = sample_branches(target, L, np.random, ssm_finding_num, max_ssm)
    limits = np.asarray(CA)
    projections = [[], [], []]
    nominal = []
    samples = []
    for branch in branches:
        samples.extend(branch[:, :, None])
        for joint, bounds in enumerate(branch_bounding_box(branch)):
            projections[joint].extend(projection_intervals(*bounds))
        # A base rotation changes only J1. Project each contiguous run
        # satisfying the other limits separately to preserve gaps.
        allowed = np.all((branch[:, 1:] >= limits[1:, 0]) &
                         (branch[:, 1:] <= limits[1:, 1]), axis=1)
        edges = np.flatnonzero(np.diff(np.r_[False, allowed, False]))
        for start, stop in edges.reshape(-1, 2):
            shoulder = np.unwrap(branch[start:stop, 0])
            shifts = periodic_bounds(CA[0][0] - shoulder.max(), CA[0][1] - shoulder.min())
            nominal.extend(projection_intervals(*shifts))

    nominal = union_ranges(nominal)
    rotations = base_rotation_ranges(projections[0], CA[0])
    j1 = union_ranges([[max(a, c), min(b, d)] for a, b in nominal for c, d in rotations
                       if max(a, c) <= min(b, d)])
    j2, j3 = [any(lo <= lower and upper <= hi for lo, hi in union_ranges(ranges))
              for ranges, (lower, upper) in zip(projections[1:], CA[1:])]
    ranges = [j1, nominal if j2 else [], nominal if j3 else [],
              j1 if j2 else [], j1 if j3 else [], nominal if j2 and j3 else [],
              j1 if j2 and j3 else [], nominal]
    flags = [any(lo <= 0 <= hi for lo, hi in intervals) for intervals in ranges]
    return ranges[6], ranges, flags, samples


def plot_all_theta_3d(all_theta, x, y):
    if not all_theta:
        print(f"No all_theta points to plot for x={x}, y={y}")
        return

    theta_points = np.asarray(all_theta, dtype=float).reshape(len(all_theta), 3)

    fig_theta = plt.figure()
    ax_theta = fig_theta.add_subplot(111, projection='3d')
    ax_theta.scatter(
        theta_points[:, 0],
        theta_points[:, 1],
        theta_points[:, 2],
        s=8,
        alpha=0.8,
    )
    ax_theta.set_title(f"all_theta at x={x:.4f}, y={y:.4f}")
    ax_theta.set_xlabel("theta 1")
    ax_theta.set_ylabel("theta 2")
    ax_theta.set_zlabel("theta 3")


def wedge_to_poly3d(wedge, z_value):
    theta1, theta2 = np.radians(wedge.theta1), np.radians(wedge.theta2)
    outer_radius = wedge.r
    inner_radius = wedge.r - wedge.width

    # Outer arc coordinates
    outer_arc_x = outer_radius * np.cos(np.linspace(theta1, theta2, 100))
    outer_arc_y = outer_radius * np.sin(np.linspace(theta1, theta2, 100))

    # Inner arc coordinates
    inner_arc_x = inner_radius * np.cos(np.linspace(theta2, theta1, 100))
    inner_arc_y = inner_radius * np.sin(np.linspace(theta2, theta1, 100))

    # Combine outer and inner arcs to form a closed polygon
    x = np.concatenate([outer_arc_x, inner_arc_x])
    y = np.concatenate([outer_arc_y, inner_arc_y])
    z = np.full_like(x, z_value)

    # Create a list of (x, y, z) tuples
    vertices = list(zip(x, y, z))
    return vertices

def main_function():

    cr_list.append(0)
    color_list, sm = normalize_and_map_colors(cr_list)
    final_wedges = []
    final_colors = []

    section_length = np.sum(L) / sample_num
    x_values = (np.arange(sample_num) + 0.5) * section_length
    y_values = np.zeros(sample_num)
    points = np.column_stack((x_values, y_values))

    ring_width = 2.0*x_values[0]
    
    
    fig3, ax2d3 = plt.subplots(figsize=(6, 6))
    ax2d3.set_xlim(-np.sum(L), np.sum(L))
    ax2d3.set_ylim(-np.sum(L),np.sum(L))
    ax2d3.set_aspect('equal')
    ax2d3.set_xlabel("x", fontsize=25)
    ax2d3.set_ylabel("y", fontsize=25)
    tick_positions = [-np.sum(L)/3.0*2.0,-np.sum(L)/3.0, 0, np.sum(L)/3.0,np.sum(L)/3.0*2.0]
    ax2d3.set_xticks(tick_positions)
    ax2d3.set_yticks(tick_positions)
    circle = patches.Circle((0, 0), np.sum(L), edgecolor=color_list[-1], facecolor=color_list[-1], linewidth=0, zorder=0)
    ax2d3.add_patch(circle)
    #ax2d3.axhline(0, color='black', linewidth=1, zorder=1000)  # y=0
    #ax2d3.axvline(0, color='black', linewidth=1, zorder=1000)  # x=0
    """
    x_ticks = np.linspace(0, 3, sample_num + 1)
    tick_length = 0.05
    for x in x_ticks:
        ax2d3.plot([x, x], [0, tick_length], color='black', linewidth=1, zorder=1000)
    """
    
    
    fig = plt.figure()
    ax = fig.add_subplot(111, projection='3d')


    start = time.perf_counter()
    for i in range(len(points)):
        point = points[i]
        x, y = point

        print(point)
        beta_ranges, reliable_beta_ranges,F_list, all_theta = compute_beta_range(x, y,L,CA)  # Get multiple beta ranges
        #if x >= 0.37 and x <= 0.4:
            #print(x, y)
            #plot_all_theta_3d(all_theta, x, y)


        level=0
        for b_r_index in indices:
            level+=1
            b_r = reliable_beta_ranges[b_r_index]
            z_level = b_r_index * 2 + 2
            color = color_list[b_r_index]

            for beta_range in b_r:
                #""" original approach
                # Compute angles in degrees (as required by Wedge)
                theta1 = np.degrees(beta_range[0])  # Start angle (-π)
                theta2 = np.degrees(beta_range[1])  # End angle (π)
    
                # Calculate the outer radius for the ring (x + ring_width / 2)
                outer_radius = x + ring_width / 2.0
                inner_radius = x-ring_width/2.0
    
                wedge = Wedge(
                    center=(0, 0),
                    r=outer_radius,
                    theta1=theta1, theta2=theta2,
                    width=ring_width,
                    facecolor=color,  # Set face color to match 3D plot
                    edgecolor=color,
                    alpha=1.0,
                    zorder=level
                )
    
                wedge_2d = Wedge(
                    center=(0, 0),
                    r=outer_radius,
                    theta1=theta1, theta2=theta2,
                    width=ring_width,
                    facecolor=color,
                    edgecolor=color,
                    alpha=1.0,
                    zorder=level
                )
                
                poly3d = wedge_to_poly3d(wedge, z_level)
                # Add the wedge to the plot
                # ax.add_patch(wedge)
                ax.add_collection3d(
                    Poly3DCollection(
                        [poly3d],
                        facecolor=color,
                        edgecolor=color,
                        alpha=1.0
                    )
                )
    
                ax2d3.add_patch(wedge_2d)  # Add wedge to 2D plot
    
                if b_r_index == len(reliable_beta_ranges) - 1:
                    final_wedges.append(wedge)
                    final_colors.append(color)
    

        prefailure_beta_range=reliable_beta_ranges[-1]
        color=color_list[-2]
        for beta_range in prefailure_beta_range:
            # Compute angles in degrees (as required by Wedge)
            theta1 = np.degrees(beta_range[0])  # Start angle (-π)
            theta2 = np.degrees(beta_range[1])  # End angle (π)

            # Calculate the outer radius for the ring (x + ring_width / 2)
            outer_radius = x + ring_width / 2.0
            inner_radius = x - ring_width / 2.0

            wedge = Wedge(
                center=(0, 0),
                r=outer_radius,
                theta1=theta1, theta2=theta2,
                width=ring_width,
                facecolor=color,  # Set face color to match 3D plot
                edgecolor=color,
                alpha=1.0,
                zorder=0
            )

            wedge_2d = Wedge(
                center=(0, 0),
                r=outer_radius,
                theta1=theta1, theta2=theta2,
                width=ring_width,
                facecolor=color,
                edgecolor=color,
                alpha=1.0,
                zorder=0
            )


            ax2d3.add_patch(wedge_2d)  # Add wedge to 2D plot

            if b_r_index == len(reliable_beta_ranges) - 1:
                final_wedges.append(wedge)
                final_colors.append(color)

            poly3d = wedge_to_poly3d(wedge, 0)
            ax.add_collection3d(
                Poly3DCollection(
                    [poly3d],
                    facecolor=color,
                    edgecolor=color,
                    alpha=1.0
                )
            )

    end = time.perf_counter()
    print(f"Loop took {end - start:.6f} seconds")

    ax2d3.tick_params(axis='x', labelsize=18)  # Increase font size for X-axis ticks
    ax2d3.tick_params(axis='y', labelsize=18)  # Increase font size for Y-axis ticks
    fig3.show()

    ax.set_xlim(-np.sum(L), np.sum(L))
    ax.set_ylim(-np.sum(L), np.sum(L))
    ax.set_zlim(0, 14)
    ax.set_xlabel("x", fontsize=25)
    ax.set_ylabel("y", fontsize=25)
    tick_positions = [-np.sum(L)/3.0*2.0, 0, np.sum(L)/3.0*2.0]
    ax.set_xticks(tick_positions)
    ax.set_yticks(tick_positions)
    ax.set_aspect('equal')
    ax.tick_params(axis='x', labelsize=18)
    ax.tick_params(axis='y', labelsize=18)

    cbar = plt.colorbar(sm, ax=ax)  # Ensure colorbar is linked to the mappable
    tick_positions = np.arange(0.1, 1.1, 0.1)  # 1.1 ensures 1.0 is included
    cbar.set_ticks(tick_positions)
    cbar.set_ticklabels([f"{tick:.1f}" for tick in tick_positions])
    # Define the new labels and corresponding tick positionsq
    z_tick_labels = [r'$\mathit{F}=\emptyset$', r'$\mathit{F}=\{1\}$', r'$\mathit{F}=\{2\}$', r'$\mathit{F}=\{3\}$',
                     r'$\mathit{F}=\{1,2\}$', r'$\mathit{F}=\{1,3\}$', r'$\mathit{F}=\{2,3\}$',
                     r'$\mathit{F}=\{1,2,3\}$']
    ax.tick_params(axis='z', labelsize=18)
    z_tick_positions = [0, 2, 4, 6, 8, 10, 12, 14]  # These match your z_level values
    
    # Set the new labels on the Z-axis
    ax.set_zticks(z_tick_positions)
    ax.set_zticklabels(z_tick_labels)
    plt.show()

#main_function()



