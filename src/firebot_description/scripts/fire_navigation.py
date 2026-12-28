#!/usr/bin/env python3
"""Runs the mission: explore with SLAM, approach the fire, aim, throw."""

import math

import actionlib
import cv2
import numpy as np
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from firebot_control.msg import FireDetection
from firebot_control.srv import Throw
from geometry_msgs.msg import Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

LIDAR_X = 0.45           # LiDAR position in front of the robot's centre, m
CAMERA_X = 0.38          # camera position in front of the robot's centre, m
CATAPULT_Y = -0.2115     # the catapult throws along a line right of centre, m
FIRE_RADIUS = 0.25       # m
FIRE_HEIGHT = 0.35       # height to aim at, m


def clamp(v, limit):
    return max(-limit, min(limit, v))


class FireNavigation:
    def __init__(self):
        self.min_range = rospy.get_param("~min_throw_range", 2.0)
        self.max_range = rospy.get_param("~max_throw_range", 3.5)
        self.stand_off = rospy.get_param("~stand_off", 2.6)

        self.map = None
        self.scan = None
        self.detection = None
        self.seen_in_a_row = 0
        self.burning = True
        self.catapult = ""
        self.given_up = []      # frontier goals that could not be reached

        self.tf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.tf)
        self.cmd_vel = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.state_pub = rospy.Publisher("/firebot/mission_state", String, queue_size=1, latch=True)
        rospy.Subscriber("/map", OccupancyGrid, lambda m: setattr(self, "map", m))
        rospy.Subscriber("/scan", LaserScan, lambda m: setattr(self, "scan", m))
        rospy.Subscriber("/firebot/fire_detection", FireDetection, self.on_detection)
        rospy.Subscriber("/firebot/fire_burning", Bool, lambda m: setattr(self, "burning", m.data))
        rospy.Subscriber("/firebot/catapult_state", String, lambda m: setattr(self, "catapult", m.data))
        self.throw = rospy.ServiceProxy("/firebot/throw", Throw)
        self.move_base = actionlib.SimpleActionClient("move_base", MoveBaseAction)
        rospy.on_shutdown(self.stop)

    # Inputs

    def on_detection(self, msg):
        self.seen_in_a_row = self.seen_in_a_row + 1 if msg.found else 0
        if msg.found:
            self.detection = msg

    def fire_visible(self):
        """True once several frames in a row, up to now, contain fire."""
        return (self.seen_in_a_row >= 3
                and rospy.Time.now() - self.detection.header.stamp < rospy.Duration(1.0))

    def fire_position(self):
        """Fire centre in the robot frame: (x, y, clear).

        The camera gives the bearing and a rough range. The LiDAR range is used
        when it agrees; when it does not, something stands in between and
        clear is False.
        """
        if not self.fire_visible() or self.scan is None:
            return None
        s, b, rough = self.scan, self.detection.bearing, self.detection.range
        x, y = CAMERA_X + rough * math.cos(b), rough * math.sin(b)
        ranges = np.array(s.ranges)
        angles = s.angle_min + np.arange(len(ranges)) * s.angle_increment
        lb = math.atan2(y, x - LIDAR_X)
        r = ranges[np.abs(angles - lb) < 0.04]
        r = np.where(np.isfinite(r), r, s.range_max)
        near = float(np.min(r)) + FIRE_RADIUS
        if abs(near - rough) < 0.25 * rough + 0.1:
            return LIDAR_X + near * math.cos(lb), near * math.sin(lb), True
        return x, y, False

    def robot_pose(self):
        t = self.tf.lookup_transform("map", "base_link", rospy.Time(0), rospy.Duration(2.0)).transform
        q = t.rotation
        return t.translation.x, t.translation.y, 2 * math.atan2(q.z, q.w)

    # Outputs

    def set_state(self, text):
        rospy.loginfo("Mission: %s", text)
        self.state_pub.publish(text)

    def drive(self, v=0.0, w=0.0):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd_vel.publish(cmd)

    def stop(self):
        self.move_base.cancel_all_goals()
        self.drive()

    def go_to(self, x, y, yaw, stop_when, timeout=45):
        """Drives to a map pose. Returns "arrived", "failed" or "stopped"."""
        goal = MoveBaseGoal()
        goal.target_pose.header.frame_id = "map"
        goal.target_pose.header.stamp = rospy.Time.now()
        goal.target_pose.pose.position.x = x
        goal.target_pose.pose.position.y = y
        goal.target_pose.pose.orientation.z = math.sin(yaw / 2)
        goal.target_pose.pose.orientation.w = math.cos(yaw / 2)
        self.move_base.send_goal(goal)
        end = rospy.Time.now() + rospy.Duration(timeout)
        last, moved_at = self.robot_pose(), rospy.Time.now()
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            now = self.robot_pose()
            if math.hypot(now[0] - last[0], now[1] - last[1]) > 0.1 or abs(now[2] - last[2]) > 0.2:
                last, moved_at = now, rospy.Time.now()
            if rospy.Time.now() - moved_at > rospy.Duration(12):
                rospy.logwarn("Not getting anywhere, giving up on this goal")
                break
            if stop_when():
                self.stop()
                return "stopped"
            state = self.move_base.get_state()
            if state == GoalStatus.SUCCEEDED:
                return "arrived"
            if state not in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                return "failed"
            rospy.sleep(0.1)
        self.stop()
        return "failed"

    # Exploring

    def read_map(self):
        """Occupancy grid, and each cell's distance to the nearest obstacle."""
        m = self.map
        grid = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        free_space = (grid < 25).astype(np.uint8)
        room = cv2.distanceTransform(free_space, cv2.DIST_L2, 5) * m.info.resolution
        return grid, room

    def viewpoint(self, fx, fy):
        """Nearest map pose with a clear throw at a fire at (fx, fy)."""
        grid, room = self.read_map()
        res, origin = self.map.info.resolution, self.map.info.origin.position
        x, y, _ = self.robot_pose()

        def cell(px, py):
            r, c = int((py - origin.y) / res), int((px - origin.x) / res)
            return (r, c) if 0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] else None

        best, best_cost = None, None
        for d in (self.stand_off, self.stand_off - 0.4, self.stand_off + 0.4):
            for a in np.linspace(-math.pi, math.pi, 36, endpoint=False):
                px, py = fx + d * math.cos(a), fy + d * math.sin(a)
                c = cell(px, py)
                if c is None or grid[c] < 0 or room[c] < 0.65:
                    continue
                line = [cell(px + t * (fx - px), py + t * (fy - py))
                        for t in np.linspace(0, 1 - 0.6 / d, 30)]
                if any(q is None or room[q] < 0.2 for q in line):
                    continue
                cost = math.hypot(px - x, py - y) + abs(d - self.stand_off)
                if best is None or cost < best_cost:
                    best, best_cost = (px, py, a + math.pi), cost
        return best

    def frontiers(self):
        """Reachable-looking edges between mapped floor and the unknown."""
        m = self.map
        res, origin = m.info.resolution, m.info.origin.position
        grid, room = self.read_map()
        free = (grid >= 0) & (grid < 25)
        unknown = grid < 0
        kernel = np.ones((3, 3), np.uint8)
        edge = free & (cv2.dilate(unknown.astype(np.uint8), kernel) > 0)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(edge.astype(np.uint8), connectivity=8)

        # Goals must leave room for the robot around them
        rows, cols = np.nonzero(free & (room > 0.75))
        if not len(rows):
            return []

        found = []
        for i in range(1, count):
            size = stats[i, cv2.CC_STAT_AREA] * res
            if size < 0.6:
                continue
            er, ec = np.nonzero(labels == i)
            k = np.argmin((er - er.mean()) ** 2 + (ec - ec.mean()) ** 2)
            j = np.argmin((rows - er[k]) ** 2 + (cols - ec[k]) ** 2)
            to_map = lambda r, c: (origin.x + (c + 0.5) * res, origin.y + (r + 0.5) * res)
            found.append((to_map(rows[j], cols[j]), to_map(er[k], ec[k]), size))
        return found

    def explore(self):
        self.set_state("exploring")
        retried = False
        while not rospy.is_shutdown() and not self.fire_visible():
            if self.map is None:
                rospy.sleep(0.5)
                continue
            x, y, yaw = self.robot_pose()
            best, best_cost = None, None
            for (gx, gy), (fx, fy), size in self.frontiers():
                if any(math.hypot(gx - a, gy - b) < 0.4 for a, b in self.given_up):
                    continue
                turn = abs(math.remainder(math.atan2(gy - y, gx - x) - yaw, math.tau))
                cost = math.hypot(gx - x, gy - y) + 0.5 * turn - 2.0 * min(size, 3.0)
                if best is None or cost < best_cost:
                    best, best_cost = (gx, gy, math.atan2(fy - gy, fx - gx)), cost
            if best is None:
                self.look_around()
                if self.fire_visible():
                    return True
                if retried or not self.given_up:
                    return False
                self.given_up = []      # try the skipped places once more
                retried = True
                continue
            rospy.loginfo("Exploring towards (%.1f, %.1f)", best[0], best[1])
            result = self.go_to(*best, stop_when=self.fire_visible)
            if result != "stopped":
                self.given_up.append(best[:2])   # seen from here, or unreachable
        return not rospy.is_shutdown()

    def look_around(self):
        self.stop()
        end = rospy.Time.now() + rospy.Duration(14)
        while not rospy.is_shutdown() and rospy.Time.now() < end and not self.fire_visible():
            self.drive(w=0.5)
            rospy.sleep(0.1)
        self.stop()

    # Putting the fire out

    def approach(self):
        """Gets the robot to a clear throw at the fire. False if it is lost."""
        self.set_state("approaching the fire")
        lost_since = None
        while not rospy.is_shutdown() and self.burning:
            p = self.fire_position()
            if p is None:
                self.drive()
                lost_since = lost_since or rospy.Time.now()
                if rospy.Time.now() - lost_since > rospy.Duration(5):
                    return False
                rospy.sleep(0.1)
                continue
            lost_since = None
            distance = math.hypot(p[0], p[1])
            if p[2] and self.min_range <= distance <= self.max_range:
                self.stop()
                return True
            if p[2] and distance < self.min_range:
                self.drive(-0.15)
                rospy.sleep(0.1)
                continue

            # Too far, or the line is blocked: go where the throw is clear
            x, y, yaw = self.robot_pose()
            fx = x + p[0] * math.cos(yaw) - p[1] * math.sin(yaw)
            fy = y + p[0] * math.sin(yaw) + p[1] * math.cos(yaw)
            goal = self.viewpoint(fx, fy)

            def in_range():
                q = self.fire_position()
                return (q is not None and q[2]
                        and self.min_range <= math.hypot(q[0], q[1]) <= self.stand_off + 0.3)

            result = "failed" if goal is None else self.go_to(*goal, stop_when=in_range)
            if result == "failed" or (result == "arrived" and self.fire_visible() and not in_range()):
                self.creep(in_range)
            elif not self.fire_visible():
                self.look_around()
        return True

    def creep(self, stop_when):
        """Without a usable goal: face the fire and drive at it for a bit."""
        self.stop()
        end = rospy.Time.now() + rospy.Duration(8)
        while (rospy.Time.now() < end and not rospy.is_shutdown()
               and self.fire_visible() and not stop_when()):
            b = self.detection.bearing
            if abs(b) > 0.15:
                self.drive(w=math.copysign(0.3, b))
            elif self.front_clear():
                self.drive(0.2, b)
            else:
                # Blocked: back off, so the next try starts from elsewhere
                self.drive(-0.15)
                rospy.sleep(2.0)
                break
            rospy.sleep(0.1)
        self.drive()

    def front_clear(self):
        """True if the strip the robot is about to drive through is empty."""
        r = np.array(self.scan.ranges)
        a = self.scan.angle_min + np.arange(len(r)) * self.scan.angle_increment
        r = np.where(np.isfinite(r), r, self.scan.range_max)
        x, y = r * np.cos(a), r * np.sin(a)
        return not np.any((np.abs(y) < 0.47) & (x < 0.5))

    def aim(self):
        """Turns until the fire is on the catapult's line. Returns its distance."""
        self.set_state("aiming")
        steady = []
        end = rospy.Time.now() + rospy.Duration(25)
        while not rospy.is_shutdown() and rospy.Time.now() < end:
            p = self.fire_position()
            if p is None or not p[2]:
                self.drive()
                steady = []
                rospy.sleep(0.1)
                continue
            d = math.hypot(p[0], p[1])
            error = math.atan2(p[1], p[0]) - math.asin(CATAPULT_Y / d)
            if abs(error) < 0.025:
                self.drive()
                steady.append(math.sqrt(d * d - CATAPULT_Y ** 2))
                if len(steady) >= 8:
                    return float(np.median(steady))
            else:
                steady = []
                w = clamp(1.2 * error, 0.5)
                self.drive(w=math.copysign(max(abs(w), 0.08), w))
            rospy.sleep(0.1)
        self.drive()
        return None

    def extinguish(self):
        """Throws until the fire is out. False if it is lost or out of balls."""
        while not rospy.is_shutdown() and self.burning:
            if self.catapult == "empty":
                rospy.logwarn("Out of extinguisher balls")
                return False
            if self.catapult != "ready":
                rospy.sleep(0.2)
                continue
            if not self.approach():
                return False
            distance = self.aim()
            if distance is None:
                return False
            self.set_state("throwing")
            reply = self.throw(distance, FIRE_HEIGHT)
            if not reply.success:
                rospy.logwarn("Catapult: %s", reply.message)
            end = rospy.Time.now() + rospy.Duration(3)
            while self.burning and rospy.Time.now() < end and not rospy.is_shutdown():
                rospy.sleep(0.1)
            if self.burning and reply.success:
                rospy.loginfo("Missed, trying again")
        return True

    def run(self):
        self.set_state("starting")
        self.move_base.wait_for_server()
        self.throw.wait_for_service()
        rospy.wait_for_message("/firebot/fire_detection", FireDetection)
        while not rospy.is_shutdown():
            if not self.explore():
                self.set_state("whole map explored, no fire found")
                break
            self.stop()
            if self.extinguish():
                self.set_state("fire is out")
                break
            if self.catapult == "empty":
                self.set_state("out of extinguisher balls")
                break
        self.stop()


if __name__ == "__main__":
    rospy.init_node("fire_navigation")
    try:
        FireNavigation().run()
    except rospy.ROSInterruptException:
        pass
