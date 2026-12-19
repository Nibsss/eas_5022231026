#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
mission_manager (eas_5022231026)
Mengelola urutan titik patroli dan mengirim goal ke move_base melalui actionlib.

Sumber titik patroli (tanpa mengubah kode):
  1. parameter ~patrol_points (dimuat dari config/patrol_points.yaml oleh launch), atau
  2. service /start_patrol (eas_5022231026/StartPatrol) dengan daftar Pose2D.

Topic  : sub /amcl_pose, /obstacle_status ; pub /mission_status, /patrol_markers
Service: /start_patrol (StartPatrol), /stop_patrol (std_srvs/Trigger)
Action : client move_base (move_base_msgs/MoveBaseAction)
"""
import math
import threading

import rospy
import actionlib
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from geometry_msgs.msg import Pose2D, PoseWithCovarianceStamped
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray
from tf.transformations import quaternion_from_euler, euler_from_quaternion

from eas_5022231026.msg import ObstacleStatus, MissionStatus
from eas_5022231026.srv import StartPatrol, StartPatrolResponse

STATE_TXT = {GoalStatus.SUCCEEDED: "SUCCEEDED", GoalStatus.ABORTED: "ABORTED",
             GoalStatus.REJECTED: "REJECTED", GoalStatus.PREEMPTED: "PREEMPTED",
             GoalStatus.RECALLED: "RECALLED", GoalStatus.LOST: "LOST"}


class MissionManager(object):
    def __init__(self):
        self.frame_id = rospy.get_param("~frame_id", "map")
        self.goal_timeout = rospy.get_param("~goal_timeout", 120.0)      # s per titik
        self.max_retries = rospy.get_param("~max_retries", 1)             # percobaan ulang bila gagal
        self.dwell_time = rospy.get_param("~dwell_time", 2.0)             # jeda di tiap titik (s)
        self.return_home = rospy.get_param("~return_home", True)
        self.auto_start = rospy.get_param("~auto_start", True)
        self.danger_hold = rospy.get_param("~danger_hold_time", 3.0)      # tahan goal berikutnya saat DANGER (s)

        self.lock = threading.Lock()
        self.points, self.names = self.load_points_from_param()
        self.results = ["PENDING"] * len(self.points)
        self.home = None
        self.current_pose = None
        self.obstacle = None
        self.state = "IDLE"
        self.current_index = -1
        self.current_goal = Pose2D()
        self.start_requested = False
        self.stop_requested = False

        self.status_pub = rospy.Publisher("/mission_status", MissionStatus, queue_size=10, latch=True)
        self.marker_pub = rospy.Publisher("/patrol_markers", MarkerArray, queue_size=1, latch=True)
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.amcl_cb, queue_size=1)
        rospy.Subscriber("/obstacle_status", ObstacleStatus, self.obstacle_cb, queue_size=1)
        rospy.Service("/start_patrol", StartPatrol, self.handle_start)
        rospy.Service("/stop_patrol", Trigger, self.handle_stop)

        self.client = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.loginfo("[mission_manager] menunggu action server move_base ...")
        self.client.wait_for_server()
        rospy.loginfo("[mission_manager] move_base siap. %d titik patroli dimuat.", len(self.points))
        self.publish_markers()
        self.publish_status()
        if self.auto_start and self.points:
            self.start_requested = True

    # ------------------------------------------------------------------ util
    def load_points_from_param(self):
        raw = rospy.get_param("~patrol_points", [])
        pts, names = [], []
        for i, p in enumerate(raw):
            pts.append(Pose2D(x=float(p["x"]), y=float(p["y"]), theta=float(p.get("theta", 0.0))))
            names.append(str(p.get("name", "P%d" % (i + 1))))
        return pts, names

    @staticmethod
    def make_goal(frame_id, p):
        g = MoveBaseGoal()
        g.target_pose.header.frame_id = frame_id
        g.target_pose.header.stamp = rospy.Time.now()
        g.target_pose.pose.position.x = p.x
        g.target_pose.pose.position.y = p.y
        q = quaternion_from_euler(0.0, 0.0, p.theta)
        g.target_pose.pose.orientation.x, g.target_pose.pose.orientation.y = q[0], q[1]
        g.target_pose.pose.orientation.z, g.target_pose.pose.orientation.w = q[2], q[3]
        return g

    # ------------------------------------------------------------- callbacks
    def amcl_cb(self, msg):
        p = msg.pose.pose
        yaw = euler_from_quaternion([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])[2]
        self.current_pose = Pose2D(x=p.position.x, y=p.position.y, theta=yaw)

    def obstacle_cb(self, msg):
        self.obstacle = msg

    def handle_start(self, req):
        with self.lock:
            if self.state in ("RUNNING", "RETURNING_HOME"):
                return StartPatrolResponse(False, "Patroli sedang berjalan, panggil /stop_patrol dulu", len(self.points))
            if len(req.points) > 0:
                self.points = list(req.points)
                if len(req.names) == len(req.points):
                    self.names = list(req.names)
                else:
                    self.names = ["P%d" % (i + 1) for i in range(len(req.points))]
            else:
                self.points, self.names = self.load_points_from_param()
            if not self.points:
                return StartPatrolResponse(False, "Daftar titik patroli kosong", 0)
            self.return_home = req.return_home
            self.results = ["PENDING"] * len(self.points)
            self.start_requested = True
            self.stop_requested = False
        self.publish_markers()
        return StartPatrolResponse(True, "Patroli dimulai", len(self.points))

    def handle_stop(self, _req):
        self.stop_requested = True
        self.client.cancel_all_goals()
        return TriggerResponse(True, "Patroli dihentikan")

    # ------------------------------------------------------------ publikasi
    def publish_status(self):
        m = MissionStatus()
        m.header.stamp = rospy.Time.now()
        m.header.frame_id = self.frame_id
        m.state = self.state
        m.current_index = self.current_index
        m.total_points = len(self.points)
        m.current_name = (self.names[self.current_index]
                          if 0 <= self.current_index < len(self.names) else
                          ("HOME" if self.state == "RETURNING_HOME" else ""))
        m.current_goal = self.current_goal
        m.point_names = list(self.names)
        m.point_results = list(self.results)
        self.status_pub.publish(m)

    def publish_markers(self):
        arr = MarkerArray()
        clear = Marker(); clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, (p, n) in enumerate(zip(self.points, self.names)):
            for kind in (Marker.ARROW, Marker.TEXT_VIEW_FACING):
                mk = Marker()
                mk.header.frame_id = self.frame_id
                mk.header.stamp = rospy.Time.now()
                mk.ns = "patrol_points" if kind == Marker.ARROW else "patrol_labels"
                mk.id = i
                mk.type = kind
                mk.pose.position.x, mk.pose.position.y = p.x, p.y
                q = quaternion_from_euler(0, 0, p.theta)
                mk.pose.orientation.z, mk.pose.orientation.w = q[2], q[3]
                if kind == Marker.ARROW:
                    mk.scale.x, mk.scale.y, mk.scale.z = 0.4, 0.08, 0.08
                    mk.color.r, mk.color.g, mk.color.b, mk.color.a = 1.0, 0.5, 0.0, 1.0
                else:
                    mk.pose.position.z = 0.35
                    mk.scale.z = 0.25
                    mk.text = "%d: %s" % (i + 1, n)
                    mk.color.r = mk.color.g = mk.color.b = mk.color.a = 1.0
                arr.markers.append(mk)
        self.marker_pub.publish(arr)

    # ----------------------------------------------------------------- misi
    def wait_if_danger(self):
        """Keputusan berbasis persepsi: tunda goal baru selama rintangan DANGER terlalu dekat."""
        t0 = rospy.Time.now()
        while (not rospy.is_shutdown() and self.obstacle is not None
               and self.obstacle.level == ObstacleStatus.DANGER
               and (rospy.Time.now() - t0).to_sec() < self.danger_hold):
            rospy.logwarn_throttle(1.0, "[mission_manager] rintangan %.2f m, menunda goal" % self.obstacle.min_distance)
            rospy.sleep(0.2)

    def go_to(self, p, label):
        """Kirim satu goal (dengan retry). Return True bila tercapai."""
        for attempt in range(self.max_retries + 1):
            if self.stop_requested or rospy.is_shutdown():
                return False
            self.wait_if_danger()
            self.current_goal = p
            self.publish_status()
            rospy.loginfo("[mission_manager] -> %s (x=%.2f, y=%.2f, th=%.2f) percobaan %d",
                          label, p.x, p.y, p.theta, attempt + 1)
            self.client.send_goal(self.make_goal(self.frame_id, p))
            finished = self.client.wait_for_result(rospy.Duration(self.goal_timeout))
            if not finished:
                self.client.cancel_goal()
                rospy.logwarn("[mission_manager] %s timeout %.0f s", label, self.goal_timeout)
                continue
            st = self.client.get_state()
            rospy.loginfo("[mission_manager] %s selesai: %s", label, STATE_TXT.get(st, str(st)))
            if st == GoalStatus.SUCCEEDED:
                return True
        return False

    def run_patrol(self):
        if self.home is None:
            # titik awal = pose AMCL saat misi dimulai (fallback parameter ~home)
            if self.current_pose is not None:
                self.home = Pose2D(self.current_pose.x, self.current_pose.y, self.current_pose.theta)
            else:
                h = rospy.get_param("~home", {"x": 0.0, "y": 0.0, "theta": 0.0})
                self.home = Pose2D(float(h["x"]), float(h["y"]), float(h["theta"]))
        rospy.loginfo("[mission_manager] titik awal: (%.2f, %.2f, %.2f)", self.home.x, self.home.y, self.home.theta)
        t_start = rospy.Time.now()
        self.state = "RUNNING"
        for i, p in enumerate(self.points):
            if self.stop_requested or rospy.is_shutdown():
                break
            self.current_index = i
            ok = self.go_to(p, self.names[i])
            self.results[i] = "REACHED" if ok else "FAILED"
            self.publish_status()
            if ok:
                rospy.sleep(self.dwell_time)
        if self.return_home and not self.stop_requested and not rospy.is_shutdown():
            self.state = "RETURNING_HOME"
            self.current_index = -1
            ok = self.go_to(self.home, "HOME")
            rospy.loginfo("[mission_manager] kembali ke titik awal: %s", "OK" if ok else "GAGAL")
        self.state = "STOPPED" if self.stop_requested else "FINISHED"
        self.current_index = -1
        self.publish_status()
        n_ok = self.results.count("REACHED")
        rospy.loginfo("[mission_manager] misi %s: %d/%d titik tercapai, durasi %.1f s",
                      self.state, n_ok, len(self.points), (rospy.Time.now() - t_start).to_sec())
        for n, r in zip(self.names, self.results):
            rospy.loginfo("    %-15s %s", n, r)

    def spin(self):
        rate = rospy.Rate(5)
        while not rospy.is_shutdown():
            if self.start_requested:
                self.start_requested = False
                self.stop_requested = False
                # beri waktu AMCL menerima pose awal
                t0 = rospy.Time.now()
                while self.current_pose is None and (rospy.Time.now() - t0).to_sec() < 5.0 and not rospy.is_shutdown():
                    rospy.sleep(0.1)
                self.run_patrol()
            self.publish_status()
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("mission_manager")
    try:
        MissionManager().spin()
    except rospy.ROSInterruptException:
        pass
