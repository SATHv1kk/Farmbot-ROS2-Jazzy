#!/usr/bin/env python3
# Copyright 2026 Sathvik
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Benchmark every OMPL planner configured for the 'gantry' planning group.

Sends N random joint-space goals to each of the 23 planners in
config/ompl_planning.yaml via the /move_action action server
(plan_only=True, no execution needed), and records planning time,
success rate, and resulting path length. Requires move_group to
already be running (e.g. `ros2 launch farmbot_genesis_moveit_config
demo.launch.py`).

Writes a CSV of raw samples and a markdown summary table to
docs/planner_benchmark.{csv,md}, plus a bar chart PNG comparing mean
planning time and success rate across planners.
"""

import argparse
import csv
import os
import random
import statistics
import sys

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

JOINT_LIMITS = {
    'x_axis_joint': (0.0, 2.7),
    'y_axis_joint': (0.0, 1.3),
    'z_axis_joint': (-0.4, 0.0),
}

PLANNERS = [
    'SBL', 'EST', 'LBKPIECE', 'BKPIECE', 'KPIECE', 'RRT', 'RRTConnect',
    'RRTstar', 'TRRT', 'PRM', 'PRMstar', 'FMT', 'BFMT', 'PDST', 'STRIDE',
    'BiTRRT', 'LBTRRT', 'BiEST', 'ProjEST', 'LazyPRM', 'LazyPRMstar',
    'SPARS', 'SPARStwo',
]

GROUP_NAME = 'gantry'
ALLOWED_PLANNING_TIME = 5.0
TOLERANCE = 0.01

# Hard ceiling on how long one trial may block. Generously above
# ALLOWED_PLANNING_TIME, which move_group honours only when the planner
# returns at all: geometric::FMT segfaults its planning thread inside OMPL
# on this robot, so its /move_action goal never gets a result and an
# untimed wait hangs the whole benchmark. move_group itself survives (only
# the planning thread dies), so a timed-out trial is recorded as a failure
# and the remaining planners still run.
RESULT_TIMEOUT = ALLOWED_PLANNING_TIME + 15.0
GOAL_ACCEPT_TIMEOUT = 10.0


def _random_goal(rng):
    """Return a random joint-space goal within the gantry's limits."""
    return {
        joint: rng.uniform(lo, hi)
        for joint, (lo, hi) in JOINT_LIMITS.items()
    }


def _fmt(value: float) -> str:
    """Render a measurement as '--' when it is nan (no successful trial)."""
    return '--' if value != value else f'{value:.4f}'


def _path_length(joint_trajectory):
    """Return the summed joint-space L2 distance along a trajectory."""
    points = joint_trajectory.points
    total = 0.0
    for prev, cur in zip(points, points[1:]):
        total += sum(
            (a - b) ** 2 for a, b in zip(cur.positions, prev.positions)
        ) ** 0.5
    return total


def _build_goal(planner_id, joint_goal):
    goal = MoveGroup.Goal()
    goal.request.group_name = GROUP_NAME
    goal.request.planner_id = planner_id
    goal.request.num_planning_attempts = 1
    goal.request.allowed_planning_time = ALLOWED_PLANNING_TIME
    constraints = Constraints()
    for joint, position in joint_goal.items():
        jc = JointConstraint()
        jc.joint_name = joint
        jc.position = position
        jc.tolerance_above = TOLERANCE
        jc.tolerance_below = TOLERANCE
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
    goal.request.goal_constraints = [constraints]
    goal.planning_options.plan_only = True
    return goal


class PlannerBenchmark(Node):
    """Send plan-only MoveGroup goals for each configured OMPL planner."""

    def __init__(self, trials_per_planner: int, seed: int) -> None:
        """Set up the action client and RNG for goal generation."""
        super().__init__('planner_benchmark')
        self._client = ActionClient(self, MoveGroup, '/move_action')
        self._rng = random.Random(seed)
        self._trials = trials_per_planner

    def run_all(self) -> list:
        """Run every planner for the configured number of trials."""
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error(
                'move_group action server not available -- is '
                'demo.launch.py running?')
            sys.exit(1)

        results = []
        for planner in PLANNERS:
            for trial in range(self._trials):
                joint_goal = _random_goal(self._rng)
                sample = self._run_one(planner, joint_goal)
                results.append(sample)
                self.get_logger().info(
                    f'{planner:12s} trial {trial + 1}/{self._trials}: '
                    f'{"OK " if sample["success"] else "FAIL"} '
                    f'{_fmt(sample["planning_time"])}s '
                    f'{sample["note"]}'.rstrip()
                )
        return results

    @staticmethod
    def _failed(planner_id: str, note: str) -> dict:
        return {
            'planner': planner_id,
            'success': False,
            'planning_time': float('nan'),
            'path_length': float('nan'),
            'note': note,
        }

    def _run_one(self, planner_id: str, joint_goal: dict) -> dict:
        goal = _build_goal(planner_id, joint_goal)
        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=GOAL_ACCEPT_TIMEOUT)
        goal_handle = future.result()
        if goal_handle is None:
            return self._failed(planner_id, 'no response to goal')
        if not goal_handle.accepted:
            return self._failed(planner_id, 'goal rejected')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=RESULT_TIMEOUT)
        wrapper = result_future.result()
        if wrapper is None:
            return self._failed(planner_id, 'timed out (planner crashed?)')
        result = wrapper.result

        success = result.error_code.val == 1  # MoveItErrorCodes.SUCCESS
        path_length = (
            _path_length(result.planned_trajectory.joint_trajectory)
            if success else float('nan')
        )
        return {
            'planner': planner_id,
            'success': success,
            'planning_time': result.planning_time,
            'path_length': path_length,
            'note': '' if success else f'error_code {result.error_code.val}',
        }


def _summarize(results: list) -> list:
    """Aggregate raw per-trial samples into one row per planner."""
    summary = []
    for planner in PLANNERS:
        rows = [r for r in results if r['planner'] == planner]
        successes = [r for r in rows if r['success']]
        notes = {r['note'] for r in rows if not r['success'] and r['note']}
        summary.append({
            'planner': planner,
            'trials': len(rows),
            'success_rate': len(successes) / len(rows) if rows else 0.0,
            'note': '; '.join(sorted(notes)),
            'mean_planning_time': (
                statistics.mean(r['planning_time'] for r in successes)
                if successes else float('nan')
            ),
            'mean_path_length': (
                statistics.mean(r['path_length'] for r in successes)
                if successes else float('nan')
            ),
        })
    return summary


def _write_csv(results: list, path: str) -> None:
    with open(path, 'w', newline='') as f:
        writer = csv.DictWriter(
            f, fieldnames=['planner', 'success', 'planning_time',
                           'path_length', 'note'])
        writer.writeheader()
        writer.writerows(results)


def _write_markdown(summary: list, path: str, trials: int) -> None:
    lines = [
        '# OMPL Planner Benchmark',
        '',
        (f'{len(PLANNERS)} planners x {trials} trials each, random '
         f'joint-space goals within the full range of motion of the '
         f'gantry, `allowed_planning_time={ALLOWED_PLANNING_TIME}s`.'),
        '',
        'Means are over successful trials only; `--` means no trial '
        'succeeded.',
        '',
        '| Planner | Success Rate | Mean Planning Time (s) |'
        ' Mean Path Length | Notes |',
        '|---|---|---|---|---|',
    ]
    for row in sorted(
            summary, key=lambda r: r['mean_planning_time']
            if r['mean_planning_time'] == r['mean_planning_time']
            else float('inf')):
        lines.append(
            f"| {row['planner']} | {row['success_rate']:.0%} | "
            f"{_fmt(row['mean_planning_time'])} | "
            f"{_fmt(row['mean_path_length'])} | {row['note']} |"
        )
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')


def _write_chart(summary: list, path: str) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    ordered = sorted(summary, key=lambda r: r['planner'])
    names = [r['planner'] for r in ordered]
    # A planner where every trial failed has a nan mean, which matplotlib
    # silently draws as no bar at all -- indistinguishable from a genuine
    # 0.0s result. Draw it as a zero-height bar instead; the 0% success
    # bar directly below is what identifies it as a failure.
    times = [
        0.0 if r['mean_planning_time'] != r['mean_planning_time']
        else r['mean_planning_time']
        for r in ordered
    ]
    rates = [r['success_rate'] * 100 for r in ordered]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 9))

    ax1.bar(names, times, color='#4C72B0')
    ax1.set_ylabel('Mean planning time (s)')
    ax1.set_title(
        'FarmBot Genesis gantry -- OMPL planner benchmark')
    ax1.tick_params(axis='x', rotation=90)

    ax2.bar(names, rates, color='#55A868')
    ax2.set_ylabel('Success rate (%)')
    ax2.set_ylim(0, 105)
    ax2.tick_params(axis='x', rotation=90)

    fig.tight_layout()
    fig.savefig(path, dpi=150)


def main() -> None:
    """Entry point: run the benchmark and write CSV/markdown/chart."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--trials', type=int, default=5,
        help='Trials per planner (default: 5)')
    parser.add_argument(
        '--seed', type=int, default=42,
        help='RNG seed for reproducible goals')
    parser.add_argument(
        '--out-dir', default=None,
        help='Output directory (default: repo docs/)')
    args = parser.parse_args()

    # realpath, not abspath: under --symlink-install, __file__ is the
    # install-space symlink, and dirname-walking that (rather than what
    # it points to) lands in install/.../docs instead of the repo's own
    # docs/ folder.
    out_dir = args.out_dir or os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.realpath(__file__))))), 'docs')
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init()
    node = PlannerBenchmark(args.trials, args.seed)
    try:
        results = node.run_all()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    summary = _summarize(results)
    _write_csv(results, os.path.join(out_dir, 'planner_benchmark.csv'))
    _write_markdown(
        summary, os.path.join(out_dir, 'planner_benchmark.md'), args.trials)
    _write_chart(summary, os.path.join(out_dir, 'planner_benchmark.png'))
    print(f'Wrote results to {out_dir}/planner_benchmark.{{csv,md,png}}')


if __name__ == '__main__':
    main()
