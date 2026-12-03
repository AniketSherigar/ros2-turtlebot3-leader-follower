import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import math
from collections import deque


class BreadcrumbFollower(Node):
    def __init__(self):
        super().__init__('breadcrumb_follower_node')

        # --- tunable parameters ---
        self.drop_distance = 0.15        # leader must move this far to drop a new crumb [m]
        self.accept_radius = 0.15        # how close to count a crumb as "reached" [m]
        self.min_queue = 3               # keep at least this many crumbs (safety gap)
        self.kp_linear = 0.6
        self.kp_angular = 1.8
        self.max_linear = 0.18
        self.max_angular = 1.5

        # --- state ---
        self.crumbs = deque()            # queue of leader (x, y) waypoints
        self.leader_pose = None          # latest leader (x, y)
        self.follower_pose = None        # latest follower (x, y, yaw)

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # subscribe to BOTH robots' odometry
        self.create_subscription(Odometry, '/TB3_1/odom', self.leader_cb, qos)
        self.create_subscription(Odometry, '/TB3_4/odom', self.follower_cb, qos)

        # publisher to follower
        self.pub = self.create_publisher(Twist, '/TB3_4/cmd_vel', 10)

        # control loop at 10 Hz
        self.create_timer(0.1, self.control_loop)

        self.get_logger().info('Breadcrumb follower started.')

    @staticmethod
    def yaw_from_quat(q):
        # extract yaw (rotation about z) from a quaternion
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny, cosy)

    @staticmethod
    def normalize(a):
        # wrap angle to [-pi, pi]
        while a > math.pi:
            a -= 2 * math.pi
        while a < -math.pi:
            a += 2 * math.pi
        return a

    def leader_cb(self, msg):
        p = msg.pose.pose.position
        self.leader_pose = (p.x, p.y)
        # drop a breadcrumb if the leader has moved far enough from the last one
        if not self.crumbs:
            self.crumbs.append((p.x, p.y))
        else:
            lx, ly = self.crumbs[-1]
            if math.hypot(p.x - lx, p.y - ly) >= self.drop_distance:
                self.crumbs.append((p.x, p.y))

    def follower_cb(self, msg):
        p = msg.pose.pose.position
        yaw = self.yaw_from_quat(msg.pose.pose.orientation)
        self.follower_pose = (p.x, p.y, yaw)

    def control_loop(self):
        if self.follower_pose is None or not self.crumbs:
            return

        fx, fy, fyaw = self.follower_pose

        # keep a safety gap: if too few crumbs remain, we've nearly caught up -> stop
        if len(self.crumbs) <= self.min_queue:
            self.pub.publish(Twist())
            return

        # target the OLDEST crumb (front of the queue)
        tx, ty = self.crumbs[0]

        # vector from follower to target crumb
        dx = tx - fx
        dy = ty - fy
        dist = math.hypot(dx, dy)

        # if we've reached this crumb, drop it and target the next
        if dist < self.accept_radius:
            self.crumbs.popleft()
            return

        # angle to the crumb, relative to the follower's heading
        target_angle = math.atan2(dy, dx)
        angle_error = self.normalize(target_angle - fyaw)

        # P-controller
        linear = self.kp_linear * dist
        angular = self.kp_angular * angle_error

        # slow down while turning hard (don't drive fast when badly misaligned)
        if abs(angle_error) > 0.5:
            linear = 0.0

        linear = max(0.0, min(self.max_linear, linear))
        angular = max(-self.max_angular, min(self.max_angular, angular))

        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.pub.publish(cmd)

        self.get_logger().info(
            f'crumbs={len(self.crumbs)} target_d={dist:.2f}m '
            f'ang_err={math.degrees(angle_error):.0f}deg -> v={linear:.2f} w={angular:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = BreadcrumbFollower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()