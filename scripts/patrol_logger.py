#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
patrol_logger (eas_5022231026)
Pencatat metrik dan visualisasi jalur misi:
  - publish /patrol_path (nav_msgs/Path dari /amcl_pose) dan /odom_path (dari /odom) untuk RViz
  - mencatat jarak tempuh, durasi, jarak rintangan minimum, dan hasil tiap titik
  - menyimpan ringkasan ke CSV (~output_dir) saat misi selesai / node dimatikan
"""
import csv
import math
import os
import time

import rospy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from eas_5022231026.msg import MissionStatus, ObstacleStatus


class PatrolLogger(object):
    def __init__(self):
        self.out_dir = os.path.expanduser(rospy.get_param("~output_dir", "~/.ros/eas_logs"))
        self.min_step = rospy.get_param("~min_step", 0.05)  # m, jarak minimum antar pose pada Path
        if not os.path.isdir(self.out_dir):
            os.makedirs(self.out_dir)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.pose_csv = os.path.join(self.out_dir, "poses_%s.csv" % stamp)
        self.sum_csv = os.path.join(self.out_dir, "summary_%s.csv" % stamp)
        self.pose_f = open(self.pose_csv, "w")
        self.pose_w = csv.writer(self.pose_f)
        self.pose_w.writerow(["t", "source", "x", "y", "qz", "qw"])

        self.amcl_path = Path(); self.amcl_path.header.frame_id = "map"
        self.odom_path = Path(); self.odom_path.header.frame_id = "odom"
        self.path_pub = rospy.Publisher("/patrol_path", Path, queue_size=1, latch=True)
        self.odom_path_pub = rospy.Publisher("/odom_path", Path, queue_size=1, latch=True)

        self.dist_amcl = 0.0
        self.dist_odom = 0.0
        self.last_amcl = None
        self.last_odom = None
        self.min_obstacle = float("inf")
        self.t_start = None
        self.t_end = None
        self.last_status = None
        self.saved = False

        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_cb, queue_size=10)
        rospy.Subscriber("/odom", Odometry, self.odom_cb, queue_size=10)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self.obs_cb, queue_size=10)
        rospy.Subscriber("/mission_status", MissionStatus, self.status_cb, queue_size=10)
        rospy.on_shutdown(self.save_summary)
        rospy.loginfo("[patrol_logger] log ke %s", self.out_dir)

    def _append(self, path, pub, header, pose, last, src):
        p = pose.position
        if last is not None and math.hypot(p.x - last[0], p.y - last[1]) < self.min_step:
            return last, 0.0
        ps = PoseStamped(); ps.header = header; ps.pose = pose
        path.poses.append(ps)
        path.header.stamp = header.stamp
        pub.publish(path)
        self.pose_w.writerow(["%.3f" % header.stamp.to_sec(), src, "%.4f" % p.x, "%.4f" % p.y,
                              "%.5f" % pose.orientation.z, "%.5f" % pose.orientation.w])
        d = 0.0 if last is None else math.hypot(p.x - last[0], p.y - last[1])
        return (p.x, p.y), d

    def amcl_cb(self, msg):
        self.last_amcl, d = self._append(self.amcl_path, self.path_pub, msg.header, msg.pose.pose,
                                         self.last_amcl, "amcl")
        self.dist_amcl += d

    def odom_cb(self, msg):
        self.last_odom, d = self._append(self.odom_path, self.odom_path_pub, msg.header, msg.pose.pose,
                                         self.last_odom, "odom")
        self.dist_odom += d

    def obs_cb(self, msg):
        if self.last_status is not None and self.last_status.state in ("RUNNING", "RETURNING_HOME"):
            self.min_obstacle = min(self.min_obstacle, msg.min_distance)

    def status_cb(self, msg):
        prev = self.last_status.state if self.last_status else None
        if msg.state == "RUNNING" and prev != "RUNNING" and self.t_start is None:
            self.t_start = rospy.Time.now()
        if msg.state in ("FINISHED", "STOPPED") and prev in ("RUNNING", "RETURNING_HOME"):
            self.t_end = rospy.Time.now()
            self.last_status = msg
            self.save_summary()
        self.last_status = msg

    def save_summary(self):
        try:
            self.pose_f.flush()
        except ValueError:
            pass
        if self.saved or self.last_status is None:
            return
        self.saved = True
        dur = 0.0
        if self.t_start is not None:
            dur = ((self.t_end or rospy.Time.now()) - self.t_start).to_sec()
        st = self.last_status
        with open(self.sum_csv, "w") as f:
            w = csv.writer(f)
            w.writerow(["metric", "value"])
            w.writerow(["state", st.state])
            w.writerow(["duration_s", "%.1f" % dur])
            w.writerow(["distance_amcl_m", "%.2f" % self.dist_amcl])
            w.writerow(["distance_odom_m", "%.2f" % self.dist_odom])
            w.writerow(["min_obstacle_m", "%.3f" % (self.min_obstacle if math.isfinite(self.min_obstacle) else -1)])
            w.writerow(["points_reached", "%d/%d" % (list(st.point_results).count("REACHED"), st.total_points)])
            for n, r in zip(st.point_names, st.point_results):
                w.writerow(["point_" + n, r])
        rospy.loginfo("[patrol_logger] ringkasan: durasi %.1f s, jarak %.2f m, min rintangan %.2f m -> %s",
                      dur, self.dist_amcl, self.min_obstacle, self.sum_csv)


if __name__ == "__main__":
    rospy.init_node("patrol_logger")
    PatrolLogger()
    rospy.spin()
