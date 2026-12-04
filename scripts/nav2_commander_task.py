#!/usr/bin/env python3
"""Module C: 3-waypoint mission with Nav2 Simple Commander + /pause_nav abort.

* Sends 3 waypoints (map frame) through BasicNavigator.followWaypoints().
* Monitors /pause_nav (std_msgs/Bool). On True: logs a warning and cancels the active task.

Design notes
* waitUntilNav2Active() is deliberately NOT called: it blocks until the 'amcl' and
  'bt_navigator' lifecycle nodes report 'active'. The mock server has neither, so it would
  hang forever. followWaypoints() itself waits for the 'follow_waypoints' action server.
* The /pause_nav subscription lives on the BasicNavigator node, so its callback runs
  whenever isTaskComplete() spins that node (every <= 0.1 s).
* The callback only sets a flag. cancelTask() spins the node itself, so calling it from
  inside a callback would be a nested spin; the main loop performs the cancel instead.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import Bool

# (x [m], y [m], yaw [rad]) in the map frame. Spaced >= 2 m apart so that a vehicle with a
# 1.2 m minimum turning radius can connect consecutive headings without a 3-point turn.
WAYPOINTS = [
    (2.0, 0.0, 0.0),             # 1: drive straight ahead (east)
    (4.0, 2.0, math.pi / 2),     # 2: left arc, now heading north
    (2.0, 4.0, math.pi),         # 3: left arc, now heading west
]


def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()
    navigator = BasicNavigator(node_name='nav2_commander_task')
    log = navigator.get_logger()

    state = {'pause_requested': False}

    def pause_cb(msg: Bool):
        if msg.data and not state['pause_requested']:
            state['pause_requested'] = True
            log.warn('/pause_nav = True received -> aborting active navigation task!')

    navigator.create_subscription(Bool, '/pause_nav', pause_cb, 10)

    poses = [make_pose(navigator, *wp) for wp in WAYPOINTS]
    for i, (x, y, yaw) in enumerate(WAYPOINTS, start=1):
        log.info(f'Waypoint {i}: x={x:.1f} y={y:.1f} yaw={math.degrees(yaw):.0f} deg (map)')

    if not navigator.followWaypoints(poses):
        log.error('FollowWaypoints goal was rejected')
        navigator.destroy_node()
        rclpy.try_shutdown()
        return

    cancel_sent = False
    try:
        while not navigator.isTaskComplete():          # spins the node ~0.1 s per call
            if state['pause_requested'] and not cancel_sent:
                navigator.cancelTask()
                cancel_sent = True
                log.warn('Cancel request sent to the FollowWaypoints action server')
    except KeyboardInterrupt:
        log.warn('Ctrl-C: cancelling mission')
        navigator.cancelTask()

    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        log.info('Mission complete: all 3 waypoints reached')
    elif result == TaskResult.CANCELED:
        log.warn('Mission ABORTED by /pause_nav (task canceled)')
    elif result == TaskResult.FAILED:
        log.error('Mission failed')
    else:
        log.error(f'Mission ended with unknown status: {result}')

    navigator.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
