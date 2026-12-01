import math
from collections import deque
from statistics import median

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class CmdVelLimiter(Node):
    MAX_REVERSE_SPEED = 0.08  # m/s
    MAX_LATERAL_SPEED = 0.05  # m/s
    MAX_YAW_RATE = 0.12  # rad/s
    MIN_TURN_RATE = 0.06  # rad/s
    TURN_COMPENSATION = 0.05  # m of longitudinal compensation per rad of clockwise turn
    LEFT_TURN_COMPENSATION = 0.014 / 0.12  # m per rad
    LINEAR_ACCEL = 0.10  # m/s^2
    YAW_ACCEL = 0.20  # rad/s^2
    MODE_SETTLE = 0.25  # s after braking before another gait
    REVERSE_BRAKE_AFTER = 3.85  # s of reverse commands before starting the 0.80 s braking ramp
    TURN_BRAKE_AFTER = 9.0  # s of turning in one direction before braking
    REVERSE_REST = 1.40  # s stopped after braking at a motion limit
    STOPPED_LINEAR_SPEED = 0.025  # m/s
    STOPPED_YAW_RATE = 0.05  # rad/s
    ODOM_TIMEOUT = 0.25  # s of simulation time
    STOPPED_WINDOW_NS = 350_000_000
    REQUEST_TIMEOUT = 0.50  # s of simulation time
    PERIOD = 0.02

    def __init__(self):
        super().__init__('cmd_vel_limiter')
        self.request = (0.0, 0.0, 0.0)
        self.applied = self.request
        self.request_time = None
        self.last_motion_time = None
        self.last_motion_mode = None
        self.odom_motion = deque()
        self.reverse_motion_time = 0.0
        self.turn_motion_time = 0.0
        self.turn_direction = 0.0
        self.motion_pause = False
        self.stopped_since = None
        self.last_tick = self.get_clock().now()
        self.output = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Twist, '/t5/cmd_vel_requested', self.receive, 1)
        self.create_subscription(Odometry, '/odom', self.receive_odom, qos_profile_sensor_data)
        self.create_timer(self.PERIOD, self.tick)

    @staticmethod
    def motion_mode(command):
        x, y, yaw = command
        if y > 0.0:
            return 'left'
        if y < 0.0:
            return 'right'
        if yaw > 0.0:
            return 'left_turn'
        if yaw < 0.0:
            return 'right_turn'
        if x:
            return 'backward'
        return None

    def turn_compensation(self, yaw):
        gain = self.LEFT_TURN_COMPENSATION if yaw >= 0.0 else self.TURN_COMPENSATION
        return gain * abs(yaw)

    def receive_odom(self, message):
        twist = message.twist.twist
        linear = math.hypot(twist.linear.x, twist.linear.y)
        q = message.pose.pose.orientation
        if not all(math.isfinite(value) for value in (linear, q.x, q.y, q.z, q.w)):
            return
        heading = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        now = self.get_clock().now().nanoseconds
        while self.odom_motion and now - self.odom_motion[0][0] > self.STOPPED_WINDOW_NS:
            self.odom_motion.popleft()
        self.odom_motion.append((now, linear, heading))

    def is_stopped(self, now):
        now_ns = now.nanoseconds
        while self.odom_motion and now_ns - self.odom_motion[0][0] > self.STOPPED_WINDOW_NS:
            self.odom_motion.popleft()
        if len(self.odom_motion) < 3:
            return False
        first_time, _, first_heading = self.odom_motion[0]
        last_time, _, last_heading = self.odom_motion[-1]
        time_span = (last_time - first_time) * 1e-9
        # The reported gyro speed can have an offset during a physical stop.
        heading_change = abs(math.remainder(last_heading - first_heading, math.tau))
        return (time_span >= 0.10 and 0 <= (now_ns - last_time) * 1e-9 <= self.ODOM_TIMEOUT and
                median(sample[1] for sample in self.odom_motion) <= self.STOPPED_LINEAR_SPEED and
                heading_change <= self.STOPPED_YAW_RATE * time_span)

    def update_motion_cycle(self, now, dt):
        x, _, yaw = self.applied
        if x < 0.0:
            self.reverse_motion_time += dt
            if self.reverse_motion_time >= self.REVERSE_BRAKE_AFTER:
                self.motion_pause = True
        if yaw:
            direction = math.copysign(1.0, yaw)
            if direction != self.turn_direction:
                self.turn_direction = direction
                self.turn_motion_time = 0.0
            self.turn_motion_time += dt
            if self.turn_motion_time >= self.TURN_BRAKE_AFTER:
                self.motion_pause = True
        if any(self.applied):
            self.stopped_since = None
            return
        if self.stopped_since is None:
            self.stopped_since = now
        elif ((now - self.stopped_since).nanoseconds * 1e-9 >= self.REVERSE_REST and
              self.is_stopped(now)):
            self.reverse_motion_time = 0.0
            self.turn_motion_time = 0.0
            self.motion_pause = False

    def receive(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(value) for value in values):
            return
        x, y, yaw = values
        x = min(x, 0.0)
        reverse_weight = -x / self.MAX_REVERSE_SPEED
        yaw_weight = abs(yaw) / self.MAX_YAW_RATE
        if abs(y) > 1e-5 and abs(y) / self.MAX_LATERAL_SPEED >= max(reverse_weight, yaw_weight):
            # The Nav2 smoother can briefly supply multiple axes during a switch.
            lateral = max(-self.MAX_LATERAL_SPEED, min(self.MAX_LATERAL_SPEED, y))
            self.request = (0.0, lateral, 0.0)
        elif abs(yaw) >= self.MIN_TURN_RATE - 1e-6 and yaw_weight >= reverse_weight:
            turn = max(-self.MAX_YAW_RATE, min(self.MAX_YAW_RATE, yaw))
            self.request = (0.0, 0.0, turn)
        else:
            self.request = (max(-self.MAX_REVERSE_SPEED, x), 0.0, 0.0)
        self.request_time = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick).nanoseconds * 1e-9
        self.last_tick = now
        if dt < 0:
            self.request_time = None
            self.applied = (0.0, 0.0, 0.0)
            self.last_motion_mode = None
            self.last_motion_time = None
            self.odom_motion.clear()
            self.reverse_motion_time = 0.0
            self.turn_motion_time = 0.0
            self.turn_direction = 0.0
            self.motion_pause = False
            self.stopped_since = None
        else:
            self.update_motion_cycle(now, dt)
            dt = min(dt, 2 * self.PERIOD)
            fresh = self.request_time is not None and (
                0 <= (now - self.request_time).nanoseconds * 1e-9 <= self.REQUEST_TIMEOUT
            )
            desired = self.request if fresh and not self.motion_pause else (0.0, 0.0, 0.0)
            x, y, yaw = self.applied
            requested_mode = self.motion_mode(desired)
            if requested_mode and self.last_motion_mode and requested_mode != self.last_motion_mode:
                if ((now - self.last_motion_time).nanoseconds * 1e-9 < self.MODE_SETTLE or
                        not self.is_stopped(now)):
                    desired = (0.0, 0.0, 0.0)
            next_x, next_y, next_yaw = desired
            dx, dy, dyaw = next_x - x, next_y - y, next_yaw - yaw
            max_turn_compensation = max(self.TURN_COMPENSATION, self.LEFT_TURN_COMPENSATION)
            distance = math.hypot(dx, dy) + max_turn_compensation * abs(dyaw)
            scale = min(1.0, self.LINEAR_ACCEL * dt / distance if distance else 1.0,
                        self.YAW_ACCEL * dt / abs(dyaw) if dyaw else 1.0)
            self.applied = desired if scale == 1.0 else (x + scale * dx, y + scale * dy, yaw + scale * dyaw)
            applied_mode = self.motion_mode(self.applied)
            if applied_mode:
                self.last_motion_mode = applied_mode
            if applied_mode or x or y or yaw:
                self.last_motion_time = now
        command = Twist()
        command.linear.x, command.linear.y, command.angular.z = self.applied
        command.linear.x += self.turn_compensation(command.angular.z)
        self.output.publish(command)


def main():
    rclpy.init()
    node = CmdVelLimiter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
