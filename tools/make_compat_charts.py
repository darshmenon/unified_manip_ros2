#!/usr/bin/env python3
"""Two README charts from existing results (no ROS, no sim).

  python3 tools/make_compat_charts.py     # docs/images/distro_matrix.png, docs/images/moveit_check.png

distro_matrix: what each README claims versus what its CI workflow file actually runs, read from the files on
2026-12-18 (see ~/distro_compat_report.md). CI never ran Gazebo in any of these repos, so the Harmonic column can
only be "claimed" or "not claimed". moveit_check: output of tools/check_moveit.py from the headless run on 2026-12-18.
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

OUT = os.path.join(os.path.dirname(__file__), '..', 'docs', 'images')

# 0 not claimed, 1 claimed but CI does not run it, 2 claimed and CI runs it, 3 claimed, CI runs part of it, 4 CI workflow written, never run
COLS = ['Humble', 'Jazzy', 'Gazebo Harmonic']
ROWS = {
    'rosnav':                  ([2, 1, 1], ['claimed, CI', 'claimed', 'claimed']),
    'UR3_ROS2_PICK_AND_PLACE': ([2, 1, 1], ['claimed, CI', 'mentioned', 'claimed']),
    'multi-robot-fleet-ros2':  ([1, 0, 1], ['claimed', '', 'claimed']),
    'nav2_doctor':             ([2, 2, 0], ['claimed, CI', 'claimed, CI', '']),
    'armdoc':                  ([2, 3, 0], ['claimed, CI', 'C++ only', '']),
    'ros2_doctor_mcp':         ([1, 0, 0], ['Docker only', '', '']),
    'unified_manip_ros2':      ([4, 4, 0], ['run locally; CI not run', 'workflow, not run', '']),
}
LABELS = ['not claimed', 'claimed, CI does not run it', 'claimed and CI runs it', 'claimed, CI runs part',
          'CI workflow written, never run']
COLORS = ['#eeeeee', '#f4b183', '#70ad47', '#ffd966', '#9dc3e6']


def matrix():
    names = list(ROWS)
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    ax.imshow([ROWS[n][0] for n in names], cmap=ListedColormap(COLORS), vmin=0, vmax=4, aspect='auto')
    for i, n in enumerate(names):
        for j in range(3):
            ax.text(j, i, ROWS[n][1][j], ha='center', va='center', fontsize=8)
    ax.set_xticks(range(3), COLS)
    ax.set_yticks(range(len(names)), names)
    ax.xaxis.tick_top()
    ax.set_xticks([x - .5 for x in range(1, 3)], minor=True)
    ax.set_yticks([y - .5 for y in range(1, len(names))], minor=True)
    ax.grid(which='minor', color='white', linewidth=2)
    ax.tick_params(which='both', length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    fig.legend(handles=[Patch(color=c, label=l) for c, l in zip(COLORS, LABELS)], loc='lower center', bbox_to_anchor=(0.5, 0.03), ncol=3,
               fontsize=8, frameon=False)
    fig.suptitle('ROS 2 and Gazebo claims versus what CI runs', fontsize=11)
    fig.text(0.5, 0.0, 'From the README and CI files, read 2026-12-18. No CI here runs Gazebo.', ha='center', fontsize=7)
    fig.tight_layout(rect=(0, 0.17, 1, 0.96))
    fig.savefig(os.path.join(OUT, 'distro_matrix.png'), dpi=150)


# (waypoints, seconds) as printed by tools/check_moveit.py, 2026-12-18
MOVEIT = {'fanuc_m710ic': (10, .89), 'franka': (10, .89), 'jaco2_6dof': (14, 1.25), 'kinova_gen3': (10, .90),
          'kinova_gen3_lite': (10, .90), 'kuka_iiwa14': (10, .89), 'kuka_iiwa7': (10, .90), 'openarm_left': (10, .90),
          'openarm_right': (10, .89), 'panda': (10, .89), 'ur10': (10, .90), 'ur10e': (10, .89), 'ur3': (10, .90),
          'ur5e': (10, .89), 'xarm5': (10, .89), 'xarm6': (10, .89), 'xarm7': (10, .90)}


def moveit():
    names = list(MOVEIT)
    fig, ax = plt.subplots(figsize=(8.5, 4.4))
    ax.bar(names, [MOVEIT[n][1] for n in names], color='#4472c4')
    for i, n in enumerate(names):
        ax.text(i, MOVEIT[n][1] + .02, f'{MOVEIT[n][0]} wp', ha='center', fontsize=6.5)
    ax.set_ylabel('seconds printed by check_moveit.py')
    ax.set_ylim(0, 1.5)
    ax.set_title('MoveIt planning check, all 17 arm configs passed (headless, Humble, 2026-12-18)', fontsize=10)
    plt.setp(ax.get_xticklabels(), rotation=45, ha='right', fontsize=8)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, 'moveit_check.png'), dpi=150)


if __name__ == '__main__':
    matrix()
    moveit()
