#!/usr/bin/env python
# -*- coding: utf-8 -*-

import rospy
import math
import time
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from move_base_msgs.msg import MoveBaseActionResult

class PathMetricsRecorder:
    def __init__(self):
        self.path_sub = rospy.Subscriber('/move_base/PathPlanner/plan', Path, self.path_cb)
        self.amcl_sub = rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.amcl_cb)
        self.goal_sub = rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal_cb)
        self.result_sub = rospy.Subscriber('/move_base/result', MoveBaseActionResult, self.result_cb)
        self.odom_path_pub = rospy.Publisher('/odom_path', Path, queue_size=10)
        self.reset_all_indices()

    def reset_all_indices(self):
        self.last_goal_time = None
        self.path_planning_time = None
        self.path_length = None
        self.node_expanded = None
        self.path_stat_done = False
        self.odom_path = Path()
        self.odom_path.header.frame_id = "map"
        self.final_path_length = None
        self.turn_count = None
        self.max_turn_angle = None
        self.min_turn_angle = None
        self.min_curvature_radius = None
        self.total_nav_time = None
        self.goal_set = False

    def goal_cb(self, msg):
        self.reset_all_indices()
        self.last_goal_time = time.time()
        self.goal_set = True
        self.path_stat_done = False
        rospy.loginfo("="*60)
        rospy.loginfo("[新目标] 开始统计，起始时间 %.3f", self.last_goal_time)

    def path_cb(self, msg):
        if self.goal_set and not self.path_stat_done:
            now = time.time()
            self.path_planning_time = now - self.last_goal_time if self.last_goal_time else None
            self.path_length = self.calc_path_length(msg)
            try:
                if msg.header.frame_id and 'nodes=' in msg.header.frame_id:
                    self.node_expanded = int(msg.header.frame_id.split('nodes=')[1])
            except Exception:
                self.node_expanded = None
            self.path_stat_done = True
            rospy.loginfo("[首次路径规划输出] 耗时:%.3f 路径长:%.3f 节点扩展数:%s",
                self.path_planning_time or -1, self.path_length or -1,
                str(self.node_expanded) if self.node_expanded is not None else "-")

    def amcl_cb(self, msg):
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.odom_path.header.stamp = msg.header.stamp
        self.odom_path.poses.append(pose)
        self.odom_path_pub.publish(self.odom_path)

    def result_cb(self, msg):
        self.total_nav_time = time.time() - self.last_goal_time if self.last_goal_time else None
        self.final_path_length = self.calc_path_length(self.odom_path)
        self.turn_count, self.max_turn_angle, self.min_turn_angle = self.count_turns_and_angles(self.odom_path)
        self.min_curvature_radius = self.calc_min_curvature(self.odom_path)
        # ================最终表格输出==================
        print("\n")
        print("="*60)
        print("| {0:<30s} | {1:<20s} |".format("指标", "值"))
        print("="*60)
        print("| {0:<30s} | {1:>20.3f} |".format("首次路径规划耗时(秒)", self.path_planning_time or -1))
        print("| {0:<30s} | {1:>20.3f} |".format("首次路径长度(米)", self.path_length or -1))
        print("| {0:<30s} | {1:>20s} |".format("节点扩展数", str(self.node_expanded) if self.node_expanded is not None else "-"))
        print("| {0:<30s} | {1:>20.3f} |".format("总导航时间(秒)", self.total_nav_time or -1))
        print("| {0:<30s} | {1:>20.3f} |".format("实际运动轨迹总长度(米)", self.final_path_length or -1))
        print("| {0:<30s} | {1:>20d} |".format("轨迹拐弯数(>20°)", self.turn_count or 0))
        print("| {0:<30s} | {1:>20.1f} |".format("轨迹最大转角(°)", self.max_turn_angle or 0))
        print("| {0:<30s} | {1:>20.1f} |".format("��迹最小转角(°)", self.min_turn_angle or 0))
        print("| {0:<30s} | {1:>20.3f} |".format("轨迹最小曲率半径(米)", self.min_curvature_radius if self.min_curvature_radius is not None else float('inf')))
        print("="*60)
        print("\n")
        # ================最终表格输出==================
        rospy.loginfo("="*60)
        rospy.loginfo("[实验统计] 完成！")
        # End

    @staticmethod
    def calc_path_length(path_msg):
        poses = path_msg.poses
        l = 0.0
        for i in range(1, len(poses)):
            x0, y0 = poses[i-1].pose.position.x, poses[i-1].pose.position.y
            x1, y1 = poses[i].pose.position.x, poses[i].pose.position.y
            l += math.hypot(x1-x0, y1-y0)
        return l

    @staticmethod
    def count_turns_and_angles(path_msg):
        poses = path_msg.poses
        angle_threshold = math.radians(20)
        angles = []
        turns = 0
        for i in range(1, len(poses)-1):
            p0 = poses[i-1].pose.position
            p1 = poses[i].pose.position
            p2 = poses[i+1].pose.position
            v1 = [p1.x-p0.x, p1.y-p0.y]
            v2 = [p2.x-p1.x, p2.y-p1.y]
            n1 = math.hypot(*v1)
            n2 = math.hypot(*v2)
            if n1 == 0 or n2 == 0:
                continue
            cos_angle = (v1[0]*v2[0]+v1[1]*v2[1])/(n1*n2)
            cos_angle = min(max(cos_angle, -1.0), 1.0)
            angle = abs(math.acos(cos_angle))
            angles.append(math.degrees(angle))
            if angle > angle_threshold:
                turns += 1
        max_angle = max(angles) if angles else 0.0
        min_angle = min(angles) if angles else 0.0
        return turns, max_angle, min_angle

    @staticmethod
    def calc_min_curvature(path_msg):
        poses = path_msg.poses
        min_radius = float('inf')
        if len(poses) < 3:
            return min_radius
        for i in range(1, len(poses)-1):
            x0, y0 = poses[i-1].pose.position.x, poses[i-1].pose.position.y
            x1, y1 = poses[i].pose.position.x, poses[i].pose.position.y
            x2, y2 = poses[i+1].pose.position.x, poses[i+1].pose.position.y
            a = math.hypot(x1-x0, y1-y0)
            b = math.hypot(x2-x1, y2-y1)
            c = math.hypot(x2-x0, y2-y0)
            if a*b*c==0: continue
            k = 2*abs((x1-x0)*(y2-y0)-(x2-x0)*(y1-y0))/(a*b*c)
            if k==0: continue
            radius = 1.0/k
            if radius < min_radius:
                min_radius = radius
        return min_radius if min_radius != float('inf') else None

if __name__ == '__main__':
    rospy.init_node('odom_path_metrics_table')
    PathMetricsRecorder()
    rospy.spin()
