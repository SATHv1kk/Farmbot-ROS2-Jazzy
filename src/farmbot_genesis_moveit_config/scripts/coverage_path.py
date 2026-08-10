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
Serpentine coverage-path sweep over the gantry's bed, via Pilz LIN.

Generates a boustrophedon (serpentine) grid of waypoints covering the
full X/Y range of motion at a fixed Z height, and drives the gantry
through them with MoveIt's deterministic Pilz LIN planner -- the same
industrial linear-motion primitive a real seeding grid, watering
route, or scan sweep would run on (see docs/DESIGN.md's Future Work:
"Agronomic task planning"). Each waypoint is both planned AND
executed through the real gantry_controller, requiring
moveit_planning_execution.launch.py (or demo.launch.py) to already be
running.
"""

import argparse
import time

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

GROUP_NAME = 'gantry'
X_RANGE = (0.0, 2.7)
Y_RANGE = (0.0, 1.3)
TOLERANCE = 0.005

# Each waypoint is planned AND executed, so the wait has to cover the full
# traverse in real time, not just planning. Pilz LIN honours
# joint_limits.yaml's cartesian max_trans_vel of 0.02 m/s (halved again by
# the 0.5 velocity scaling below), so a full 2.7 m sweep across X is on the
# order of minutes -- hence a timeout in minutes rather than seconds. It is
# a backstop against a wedged move_group, not a performance target.
GOAL_ACCEPT_TIMEOUT = 10.0
EXECUTE_TIMEOUT = 600.0


def _serpentine_waypoints(rows: int, cols: int, z: float) -> list:
    """
    Return a boustrophedon sweep of the bed as a list of joint goals.

    Sweeps along X for each of `rows` Y-rows, reversing X direction on
    alternate rows so consecutive waypoints are always adjacent: the
    standard coverage-path pattern for minimising total travel, versus
    scanning every row in the same direction.
    """
    x_lo, x_hi = X_RANGE
    y_lo, y_hi = Y_RANGE
    xs = (
        [x_lo] if cols == 1 else
        [x_lo + i * (x_hi - x_lo) / (cols - 1) for i in range(cols)]
    )
    ys = (
        [y_lo] if rows == 1 else
        [y_lo + i * (y_hi - y_lo) / (rows - 1) for i in range(rows)]
    )

    waypoints = []
    for row_index, y in enumerate(ys):
        row_xs = xs if row_index % 2 == 0 else list(reversed(xs))
        for x in row_xs:
            waypoints.append({
                'x_axis_joint': x, 'y_axis_joint': y, 'z_axis_joint': z,
            })
    return waypoints


def _build_goal(joint_goal: dict) -> MoveGroup.Goal:
    goal = MoveGroup.Goal()
    goal.request.group_name = GROUP_NAME
    goal.request.pipeline_id = 'pilz_industrial_motion_planner'
    goal.request.planner_id = 'LIN'
    goal.request.num_planning_attempts = 1
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = 0.5
    goal.request.max_acceleration_scaling_factor = 0.5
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
    goal.planning_options.plan_only = False
    return goal


class CoveragePathRunner(Node):
    """Drive the gantry through a serpentine coverage sweep via Pilz LIN."""

    def __init__(self) -> None:
        """Set up the /move_action client."""
        super().__init__('coverage_path_runner')
        self._client = ActionClient(self, MoveGroup, '/move_action')

    def run(self, waypoints: list) -> list:
        """Plan and execute every waypoint in order, returning results."""
        if not self._client.wait_for_server(timeout_sec=15.0):
            self.get_logger().error(
                'move_group action server not available -- is '
                'moveit_planning_execution.launch.py running?')
            raise SystemExit(1)

        results = []
        for i, waypoint in enumerate(waypoints):
            start = time.monotonic()
            success = self._run_one(waypoint)
            elapsed = time.monotonic() - start
            results.append({
                'index': i, 'waypoint': waypoint,
                'success': success, 'elapsed': elapsed,
            })
            self.get_logger().info(
                f'Waypoint {i + 1}/{len(waypoints)} '
                f'x={waypoint["x_axis_joint"]:.3f} '
                f'y={waypoint["y_axis_joint"]:.3f}: '
                f'{"OK" if success else "FAIL"} ({elapsed:.2f}s)'
            )
        return results

    def _run_one(self, joint_goal: dict) -> bool:
        goal = _build_goal(joint_goal)
        future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=GOAL_ACCEPT_TIMEOUT)
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=EXECUTE_TIMEOUT)
        wrapper = result_future.result()
        if wrapper is None:
            self.get_logger().warning(
                'No result within %.0fs -- treating waypoint as failed.'
                % EXECUTE_TIMEOUT)
            return False
        return wrapper.result.error_code.val == 1  # MoveItErrorCodes.SUCCESS


def main() -> None:
    """Entry point: build the sweep and drive the gantry through it."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--rows', type=int, default=3,
        help='Number of Y rows (default: 3)')
    parser.add_argument(
        '--cols', type=int, default=4,
        help='Number of X columns per row (default: 4)')
    parser.add_argument(
        '--z', type=float, default=0.0,
        help='Fixed Z height for the sweep (default: 0.0)')
    args = parser.parse_args()

    waypoints = _serpentine_waypoints(args.rows, args.cols, args.z)

    rclpy.init()
    node = CoveragePathRunner()
    try:
        results = node.run(waypoints)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    succeeded = sum(1 for r in results if r['success'])
    total_time = sum(r['elapsed'] for r in results)
    print(
        f'\nCoverage sweep complete: {succeeded}/{len(results)} waypoints '
        f'reached in {total_time:.1f}s total.'
    )


if __name__ == '__main__':
    main()
