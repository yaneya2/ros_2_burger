import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from nav_msgs.msg import Odometry
from burger_interfaces.action import GoToTarget
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus

class SquareClient(Node):
    def __init__(self):
        super().__init__('square_client')

        self.declare_parameter('side_length', 0.5)
        self.side_length = self.get_parameter('side_length').value

        self.action_client = ActionClient(
            self,
            GoToTarget,
            'go_to_target'
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.start_x = None
        self.start_y = None
        self.start_yaw = None

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_odom_time = None

        self.waypoints = []
        self.current_index = 0

        self.start_timer = self.create_timer(0.5, self.start_square)


    def odom_callback(self, msg):
            """Получение координат и ориентации робота."""

            self.x = msg.pose.pose.position.x
            self.y = msg.pose.pose.position.y

            q = msg.pose.pose.orientation

            sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
            cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

            self.yaw = math.atan2(sin_yaw, cos_yaw)

            if(self.start_x is None):
                 self.start_x = self.x
                 self.start_y = self.y
                 self.start_yaw = self.yaw

            self.last_odom_time = self.get_clock().now()

    def calc_waypoints(self):
        output = []

        output.append((
            self.start_x + self.side_length * math.cos(self.start_yaw),
            self.start_y + self.side_length * math.sin(self.start_yaw)
        ))

        for i in range(1, 4):
            angle = self.start_yaw + i * math.pi / 2

            output.append((
                output[i - 1][0] + self.side_length * math.cos(angle),
                output[i - 1][1] + self.side_length * math.sin(angle)
            ))

        return output

    def start_square(self):
        if self.start_x is None:
            self.get_logger().info('Waiting for odometry...')
            return

        if not self.action_client.server_is_ready():
            self.get_logger().info('Waiting for Action Server...')
            return

        self.start_timer.cancel()

        self.waypoints = self.calc_waypoints()

        self.get_logger().info(f'Waypoints: {self.waypoints}')

        self.send_goal()

    def send_goal(self):
        x, y = self.waypoints[self.current_index]

        goal = GoToTarget.Goal()
        goal.x = x
        goal.y = y

        self.get_logger().info(
            f'Sending goal {self.current_index + 1}: '
            f'x={x:.2f}, y={y:.2f}'
        )

        future = self.action_client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback
        )

        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warning('Goal rejected')
            return

        self.get_logger().info('Goal accepted')

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        response = future.result()

        status = response.status
        result = response.result

        if status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                f'Movement stopped: {result.reason}'
            )

            if result.obstacle_distance >= 0.0:
                self.get_logger().warning(
                    f'Obstacle distance: {result.obstacle_distance:.3f} m'
                )

            return

        self.get_logger().info(
            f'Point {self.current_index + 1} reached. '
            f'Final distance: {result.final_distance:.3f} m'
        )

        self.current_index += 1

        if self.current_index < len(self.waypoints):
            self.send_goal()

        else:
            distance_to_start = math.hypot(
                self.x - self.start_x,
                self.y - self.start_y
            )

            self.get_logger().info(
                f'Square completed. '
                f'Distance to start: {distance_to_start:.3f} m'
        )

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback

        self.get_logger().info(
            f'Remaining distance: {feedback.remaining_distance:.3f} m',
            throttle_duration_sec=0.5
        )

def main(args=None):
    rclpy.init(args=args)

    node = SquareClient()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()