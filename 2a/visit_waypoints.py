#!/usr/bin/env python3
"""Task 2a: visit four waypoints on the MP1 map with Nav2 NavigateToPose.

Usage (Nav2 + AMCL already running, map loaded):
    python3 waypoints.py                 # sets the initial pose below, then drives 1->2->3->4
    python3 waypoints.py --no-initial    # you already set the pose in RViz (2D Pose Estimate)
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

INITIAL_POSE = (-2.0, 0.5, 0.0)
# Initial pose
WAYPOINTS = [
    (-2.08,  0.81, 0.0),
    (-0.43, -2.14, 0.0),
    ( 0.00,  1.77, 0.0),
    ( 0.15, -1.96, 0.0),
]
# for now random numbers

def make_pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-initial", action="store_true", help="do not publish an initial pose")
    args, _ = ap.parse_known_args()

    rclpy.init()
    nav = BasicNavigator()

    if not args.no_initial:
        nav.setInitialPose(make_pose(nav, *INITIAL_POSE))
    nav.waitUntilNav2Active()

    t_start = time.time()
    for i, (x, y, yaw) in enumerate(WAYPOINTS, start=1):
        print(f"[{i}/{len(WAYPOINTS)}] going to ({x:.2f}, {y:.2f}, yaw {yaw:.2f})")
        t0 = time.time()
        nav.goToPose(make_pose(nav, x, y, yaw))

        last = 0.0
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb and time.time() - last > 2.0:
                x = fb.current_pose.pose.position.x
                y = fb.current_pose.pose.position.y
                t = fb.navigation_time.sec
                print(f"pos=({x:.2f},{y:.2f})  t={t}s  remaining={fb.distance_remaining:.2f} m  recoveries={fb.number_of_recoveries}")
                last = time.time()

        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            print(f"    waypoint {i} reached in {time.time() - t0:.1f} s")
        else:
            print(f"    waypoint {i} FAILED ({result}); stopping")
            break
    else:
        print(f"All {len(WAYPOINTS)} waypoints visited in {time.time() - t_start:.1f} s")

    rclpy.shutdown()


if __name__ == "__main__":
    main()