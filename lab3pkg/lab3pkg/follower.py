import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import math


class Follower(Node):
    def __init__(self):
        super().__init__('follower_node')

        # --- tunable parameters ---
        self.desired_distance = 0.3      # target gap to leader [m]
        self.safety_distance = 0.25       # hard minimum - never get closer than this
        self.kp_linear = 0.8             # forward gain
        self.kp_angular = 1.2            # turning gain (lowered for smoother turns)
        self.jump_threshold = 0.20       # JDA: distance jump that splits clusters [m]
        self.leader_min_width = 0.05     # cluster width bounds [m]
        self.leader_max_width = 0.30
        self.leader_min_points = 2       # cluster size bounds
        self.leader_max_points = 60
        self.max_linear = 0.20           # speed caps (Burger safe limits)
        self.max_angular = 1.0           # lowered max turn for gentler motion

        # --- leader-lost memory ---
        self.last_seen_angle = 0.0       # remember where leader was last seen
        self.lost_counter = 0            # how many scans since we lost it
        self.lost_limit = 30             # give up after ~30 lost scans
        self.search_turn = 0.5           # turn speed while searching

        # publisher to the robot's cmd_vel (real bot: plain /cmd_vel)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # subscribe to the robot's laser (BEST_EFFORT to match the sensor)
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos)

        self.get_logger().info('Follower node started.')

    def scan_cb(self, msg):
        # 1. convert valid readings to (x, y) points with their angle
        points = []
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                points.append((x, y, r, angle))
            angle += msg.angle_increment

        if not points:
            self.handle_lost()
            return

        # 2. cluster by jump distance (consecutive points far apart = new cluster)
        clusters = []
        current = [points[0]]
        for i in range(1, len(points)):
            prev_r = points[i - 1][2]
            curr_r = points[i][2]
            if abs(curr_r - prev_r) > self.jump_threshold:
                clusters.append(current)
                current = [points[i]]
            else:
                current.append(points[i])
        clusters.append(current)

        # handle wrap-around: merge last & first cluster if their ends are close
        if len(clusters) > 1:
            if abs(clusters[0][0][2] - clusters[-1][-1][2]) <= self.jump_threshold:
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()

        # 3. pick the leader: robot-sized cluster, nearest one wins
        leader = None
        leader_dist = float('inf')
        for c in clusters:
            n = len(c)
            if n < self.leader_min_points or n > self.leader_max_points:
                continue
            x0, y0 = c[0][0], c[0][1]
            x1, y1 = c[-1][0], c[-1][1]
            width = math.hypot(x1 - x0, y1 - y0)
            if not (self.leader_min_width <= width <= self.leader_max_width):
                continue
            cx = sum(p[0] for p in c) / n
            cy = sum(p[1] for p in c) / n
            dist = math.hypot(cx, cy)
            if dist < leader_dist:
                leader_dist = dist
                leader = (cx, cy, dist)

        if leader is None:
            self.handle_lost()
            return

        # --- leader found: follow it ---
        cx, cy, dist = leader
        angle_to_leader = math.atan2(cy, cx)    # 0 = straight ahead
        self.last_seen_angle = angle_to_leader
        self.lost_counter = 0

        # turning command (proportional, gentler gain)
        angular = self.kp_angular * angle_to_leader
        angular = max(-self.max_angular, min(self.max_angular, angular))

        # safety override: too close -> back away
        if dist < self.safety_distance:
            cmd = Twist()
            cmd.linear.x = -0.10
            cmd.angular.z = angular
            self.pub.publish(cmd)
            self.get_logger().warn(
                f'Too close ({dist:.2f}m < {self.safety_distance}m)! Backing off.'
            )
            return

        # forward command from distance error
        distance_error = dist - self.desired_distance
        linear = self.kp_linear * distance_error
        linear = max(0.0, min(self.max_linear, linear))   # forward only when following

        # --- SMOOTH TURNING: scale forward speed by alignment ---
        # the more the leader is off-center, the slower we drive -> gives an ARC, not a pivot
        alignment = max(0.0, 1.0 - abs(angle_to_leader) / (math.pi / 2))
        linear = linear * alignment
        # keep a small minimum forward speed while turning so it curves instead of spinning
        if abs(angle_to_leader) < math.radians(90) and dist > self.desired_distance:
            linear = max(linear, 0.04)

        cmd = Twist()
        cmd.linear.x = linear
        cmd.angular.z = angular
        self.pub.publish(cmd)

        self.get_logger().info(
            f'Leader d={dist:.2f}m ang={math.degrees(angle_to_leader):.0f}deg '
            f'-> v={linear:.2f} w={angular:.2f}'
        )

    def handle_lost(self):
        self.lost_counter += 1
        if self.lost_counter < self.lost_limit:
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = self.search_turn if self.last_seen_angle >= 0 else -self.search_turn
            self.pub.publish(cmd)
            self.get_logger().warn(
                f'Leader lost ({self.lost_counter}) - searching toward '
                f'{"left" if self.last_seen_angle >= 0 else "right"}.'
            )
        else:
            self.stop()
            self.get_logger().warn('Leader lost - stopped searching.')

    def stop(self):
        self.pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = Follower()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()