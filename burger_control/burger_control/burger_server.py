import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.task import Future
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from burger_interfaces.action import GoToTarget


class GoToTargetServer(Node):

    def __init__(self):
        super().__init__('go_to_target_server')

        self.declare_parameter('max_linear_speed', 0.15)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('obstacle_threshold', 0.35)

        self.max_linear_speed = self.get_parameter(
            'max_linear_speed'
        ).value

        self.max_angular_speed = self.get_parameter(
            'max_angular_speed'
        ).value

        self.obstacle_threshold = self.get_parameter(
            'obstacle_threshold'
        ).value

        self.distance_tolerance = 0.05
        self.angle_tolerance = 0.1

        self.k_linear = 0.8
        self.k_angular = 1.5

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.last_odom_time = None
        self.last_scan_time = None

        self.min_obstacle_distance = float('inf')

        self.busy = False
        self.active_goal = None
        self.result_future = None
        self.goal_start_time = None

        self.cmd_vel_pub = self.create_publisher(
            TwistStamped,
            '/cmd_vel',
            10
        )

        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.action_server = ActionServer(
            self,
            GoToTarget,
            'go_to_target',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

        self.control_timer = self.create_timer(
            0.05,
            self.control_loop
        )

        self.get_logger().info('Action Server started')

    def odom_callback(self, msg):
        """Получение координат и ориентации робота."""

        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.yaw = math.atan2(sin_yaw, cos_yaw)

        self.last_odom_time = self.get_clock().now()

    def scan_callback(self, msg):
        """Поиск ближайшего препятствия в секторе ±20 градусов."""

        sector_angle = math.radians(20)
        min_distance = float('inf')
        has_valid_data = False

        for i, distance in enumerate(msg.ranges):

            angle = msg.angle_min + i * msg.angle_increment

            angle = math.atan2(
                math.sin(angle),
                math.cos(angle)
            )

            if abs(angle) > sector_angle:
                continue

            if distance == float('inf'):
                has_valid_data = True
                continue

            if not math.isfinite(distance):
                continue

            if distance < msg.range_min or distance > msg.range_max:
                continue

            has_valid_data = True

            min_distance = min(min_distance, distance)

        if has_valid_data:
            self.min_obstacle_distance = min_distance
            self.last_scan_time = self.get_clock().now()

    def goal_callback(self, goal_request):
        """Проверка возможности принять новую цель."""

        if self.busy:
            self.get_logger().warning(
                'Goal rejected: robot is busy'
            )
            return GoalResponse.REJECT

        if not (
            math.isfinite(goal_request.x)
            and math.isfinite(goal_request.y)
        ):
            self.get_logger().warning(
                'Goal rejected: invalid coordinates'
            )
            return GoalResponse.REJECT

        self.busy = True

        self.get_logger().info(
            f'Goal accepted: '
            f'x={goal_request.x:.2f}, '
            f'y={goal_request.y:.2f}'
        )

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """Обработка запроса на отмену."""

        self.get_logger().info('Cancellation requested')

        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle):
        """Запуск выполнения принятой цели."""

        self.active_goal = goal_handle
        self.goal_start_time = self.get_clock().now()

        self.result_future = Future()

        result = await self.result_future

        return result

    def control_loop(self):
        """Основной цикл управления движением."""

        if self.active_goal is None:
            return

        goal_handle = self.active_goal
        current_time = self.get_clock().now()

        target_x = goal_handle.request.x
        target_y = goal_handle.request.y

        if self.last_odom_time is not None:

            dx = target_x - self.x
            dy = target_y - self.y

            distance = math.hypot(dx, dy)

        else:
            distance = float('nan')

        if goal_handle.is_cancel_requested:
            self.finish_goal(
                'canceled',
                'Goal canceled by client',
                distance
            )
            return

        elapsed_time = (
            current_time - self.goal_start_time
        ).nanoseconds / 1e9

        if self.last_odom_time is None:

            self.stop_robot()

            if elapsed_time > 0.5:
                self.finish_goal(
                    'aborted',
                    'Odometry data unavailable',
                    distance
                )

            return

        odom_age = (
            current_time - self.last_odom_time
        ).nanoseconds / 1e9

        if odom_age > 0.5 or odom_age < 0.0:
            self.finish_goal(
                'aborted',
                'Odometry timeout',
                distance
            )
            return

        feedback = GoToTarget.Feedback()
        feedback.remaining_distance = distance

        goal_handle.publish_feedback(feedback)

        if self.last_scan_time is None:

            self.stop_robot()

            if elapsed_time > 0.5:
                self.finish_goal(
                    'aborted',
                    'Lidar data unavailable',
                    distance
                )

            return

        scan_age = (
            current_time - self.last_scan_time
        ).nanoseconds / 1e9

        if scan_age > 0.5 or scan_age < 0.0:
            self.finish_goal(
                'aborted',
                'Lidar timeout',
                distance
            )
            return

        if distance <= self.distance_tolerance:
            self.finish_goal(
                'succeeded',
                'Target reached',
                distance
            )
            return

        target_yaw = math.atan2(dy, dx)

        angle_error = target_yaw - self.yaw

        angle_error = math.atan2(
            math.sin(angle_error),
            math.cos(angle_error)
        )

        angular_speed = self.k_angular * angle_error

        angular_speed = max(
            -self.max_angular_speed,
            min(self.max_angular_speed, angular_speed)
        )

        if abs(angle_error) > self.angle_tolerance:

            linear_speed = 0.0

        else:

            if self.min_obstacle_distance <= self.obstacle_threshold:

                self.finish_goal(
                    'aborted',
                    'Obstacle detected',
                    distance,
                    self.min_obstacle_distance
                )
                return

            linear_speed = min(
                self.max_linear_speed,
                self.k_linear * distance
            )

        self.publish_velocity(
            linear_speed,
            angular_speed
        )

    def publish_velocity(self, linear_speed, angular_speed):
        """Публикация линейной и угловой скорости."""

        msg = TwistStamped()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'

        msg.twist.linear.x = linear_speed
        msg.twist.angular.z = angular_speed

        self.cmd_vel_pub.publish(msg)

    def stop_robot(self):
        """Остановка робота."""

        self.publish_velocity(0.0, 0.0)

    def finish_goal(
        self,
        status,
        reason,
        final_distance,
        obstacle_distance=-1.0
    ):
        """Завершение действия и формирование результата."""

        self.stop_robot()

        result = GoToTarget.Result()

        result.reason = reason
        result.final_distance = final_distance
        result.obstacle_distance = obstacle_distance

        if status == 'succeeded':
            self.active_goal.succeed()

        elif status == 'canceled':
            self.active_goal.canceled()

        else:
            self.active_goal.abort()

        self.get_logger().info(
            f'{reason}. '
            f'Final distance: {final_distance:.3f} m'
        )

        self.active_goal = None
        self.busy = False

        self.result_future.set_result(result)


def main(args=None):

    rclpy.init(args=args)

    node = GoToTargetServer()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.stop_robot()

        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()