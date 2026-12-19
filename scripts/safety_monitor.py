#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
safety_monitor (eas_5022231026)
Subscribe /scan (sensor_msgs/LaserScan), cari rintangan terdekat, publish /obstacle_status
(eas_5022231026/ObstacleStatus) berisi jarak, sudut, jarak sektor depan, dan level bahaya.
"""
import math
import rospy
from sensor_msgs.msg import LaserScan
from eas_5022231026.msg import ObstacleStatus


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class SafetyMonitor(object):
    def __init__(self):
        self.warn_dist = rospy.get_param("~warning_distance", 0.35)   # m
        self.danger_dist = rospy.get_param("~danger_distance", 0.18)  # m (radius burger ~0.105 m)
        self.front_half = math.radians(rospy.get_param("~front_half_angle_deg", 30.0))
        self.pub = rospy.Publisher("/obstacle_status", ObstacleStatus, queue_size=10)
        self.last_level = None
        rospy.Subscriber("/scan", LaserScan, self.scan_cb, queue_size=1)
        rospy.loginfo("[safety_monitor] warning=%.2f m, danger=%.2f m", self.warn_dist, self.danger_dist)

    def scan_cb(self, scan):
        min_d, min_a, front_d = float("inf"), 0.0, float("inf")
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
                continue
            a = wrap(scan.angle_min + i * scan.angle_increment)
            if r < min_d:
                min_d, min_a = r, a
            if abs(a) <= self.front_half and r < front_d:
                front_d = r
        msg = ObstacleStatus()
        msg.header = scan.header
        msg.min_distance = min_d if math.isfinite(min_d) else scan.range_max
        msg.min_angle = min_a
        msg.front_distance = front_d if math.isfinite(front_d) else scan.range_max
        if msg.min_distance < self.danger_dist:
            msg.level = ObstacleStatus.DANGER
        elif msg.min_distance < self.warn_dist:
            msg.level = ObstacleStatus.WARNING
        else:
            msg.level = ObstacleStatus.SAFE
        if msg.level != self.last_level:
            txt = {0: "SAFE", 1: "WARNING", 2: "DANGER"}[msg.level]
            rospy.loginfo("[safety_monitor] %s: %.2f m pada %.0f deg", txt, msg.min_distance, math.degrees(min_a))
            self.last_level = msg.level
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("safety_monitor")
    SafetyMonitor()
    rospy.spin()
