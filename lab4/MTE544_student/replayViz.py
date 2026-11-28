"""
Optional helper (not part of the graded lab code): no robot, no driving.

 * replays a logged in-lab run (inlab_data/robotPose_<run>.csv) as the orange /actualPath
 * when you click "2D Goal Pose" in RViz, plans with the A* planner from the fixed start
   (default 0,0 = where odom was reset in the lab) and publishes the green /designedPath

Run (3 terminals, nothing else is needed):
    python3 mapPublisher.py                                   # map = default in mapUtilities.py (room_trial1)
    rviz2 -d pathPlanner.rviz
    python3 replayViz.py                                      # run is hardcoded (RUN below)

Nothing is published on /cmd_vel, so nothing moves.
"""
import argparse

import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker

import planner as planner_module
from planner import planner, TRAJECTORY_PLANNER


RUN = "short"          # hardcoded: inlab_data/robotPose_short.csv + linear_short.csv


def loadDrivenPath(run):
    """x,y of the odometry while the robot was actually driving (window taken from the PID log)."""
    pose = np.genfromtxt(f"inlab_data/robotPose_{run}.csv", delimiter=",", skip_header=1)
    pid = np.genfromtxt(f"inlab_data/linear_{run}.csv", delimiter=",", skip_header=1)
    stamp = pose[:, 12]
    keep = (stamp >= pid[0, 3]) & (stamp <= pid[-1, 3])
    return pose[keep, 8], pose[keep, 9]            # odom_x, odom_y


def makeMarker(id_, x, y, rgb, stamp):
    """flat disc (like the robot marker) at x, y"""
    m = Marker()
    m.header.frame_id = "map"
    m.header.stamp = stamp
    m.ns = "start_goal"
    m.id = id_
    m.type = Marker.CYLINDER
    m.action = Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.02
    m.pose.orientation.w = 1.0
    m.scale.x = m.scale.y = 0.3
    m.scale.z = 0.04
    m.color.r, m.color.g, m.color.b = rgb
    m.color.a = 1.0
    return m


def makeLabel(id_, x, y, text, stamp):
    """white text floating just above the disc"""
    m = Marker()
    m.header.frame_id = "map"
    m.header.stamp = stamp
    m.ns = "start_goal_label"
    m.id = id_
    m.type = Marker.TEXT_VIEW_FACING
    m.action = Marker.ADD
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.3
    m.pose.orientation.w = 1.0
    m.scale.z = 0.25                      # text height [m]
    m.color.r = m.color.g = m.color.b = m.color.a = 1.0
    m.text = text
    return m


def makePath(xs, ys, stamp):
    path = Path()
    path.header.frame_id = "map"
    path.header.stamp = stamp
    for x, y in zip(xs, ys):
        p = PoseStamped()
        p.header = path.header
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.w = 1.0
        path.poses.append(p)
    return path


class ReplayViz(Node):

    def __init__(self, args):
        super().__init__("replay_viz")
        self.start = args.start

        # same planner object decisions.py uses (map + laser_sig come from planner.py / mapUtilities.py)
        self.planner = planner(TRAJECTORY_PLANNER)

        self.driven = loadDrivenPath(RUN)
        self.actualPub = self.create_publisher(Path, "/actualPath", 10)
        self.designedPub = self.create_publisher(Path, "/designedPath", 10)                    # Euclidean (green)
        self.designedManhattanPub = self.create_publisher(Path, "/designedPathManhattan", 10)  # Manhattan (blue)
        self.designed = None
        self.designedManhattan = None
        self.goal = None
        self.markerPub = self.create_publisher(Marker, "/startGoalMarkers", 10)

        self.create_subscription(PoseStamped, "/goal_pose", self.goalCallback, 10)
        self.create_timer(1.0, self.publish)
        print(f"run {RUN}: {len(self.driven[0])} odom points, start {self.start}")
        print("click 2D Goal Pose in RViz")

    def goalCallback(self, msg):
        goal = [msg.pose.position.x, msg.pose.position.y]
        print(f"goal {goal[0]:.2f}, {goal[1]:.2f}")
        self.goal = goal

        # plan the same goal with both heuristics (planner.py reads the module-level switch)
        for name, euclid in (("Euclidean", True), ("Manhattan", False)):
            planner_module.USE_EUCLIDEAN = euclid
            path = self.planner.plan(self.start, goal)
            if name == "Euclidean":
                self.designed = path
            else:
                self.designedManhattan = path
            if path is not None:
                length = np.sum(np.linalg.norm(np.diff(np.array(path), axis=0), axis=1))
                print(f"{name}: {len(path)} waypoints, {length:.2f} m")
        planner_module.USE_EUCLIDEAN = True
        self.publish()

    def publish(self):
        now = self.get_clock().now().to_msg()
        self.actualPub.publish(makePath(*self.driven, now))
        if self.goal is not None:      # start = green, goal = red (shown once a goal is received)
            self.markerPub.publish(makeMarker(0, self.start[0], self.start[1], (0.0, 0.8, 0.0), now))
            self.markerPub.publish(makeMarker(1, self.goal[0], self.goal[1], (1.0, 0.0, 0.0), now))
            self.markerPub.publish(makeLabel(2, self.start[0], self.start[1], "START", now))
            self.markerPub.publish(makeLabel(3, self.goal[0], self.goal[1], "GOAL", now))
        if self.designed:
            xs, ys = zip(*self.designed)
            self.designedPub.publish(makePath(xs, ys, now))
        if self.designedManhattan:
            xs, ys = zip(*self.designedManhattan)
            self.designedManhattanPub.publish(makePath(xs, ys, now))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--start", type=float, nargs=2, default=[0.0, 0.0], metavar=("X", "Y"))
    args = parser.parse_args()

    rclpy.init()
    node = ReplayViz(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()
