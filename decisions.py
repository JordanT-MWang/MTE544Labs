import sys
import argparse

from utilities import euler_from_quaternion, calculate_angular_error, calculate_linear_error
from pid import PID_ctrl

from rclpy import init, spin, spin_once
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry as odom, Path

from localization import localization, rawSensors, kalmanFilter
from planner import TRAJECTORY_PLANNER, POINT_PLANNER, planner
from controller import controller, trajectoryController


class decision_maker(Node):

    def __init__(self, publisher_msg, publishing_topic, qos_publisher, rate=10, motion_type=POINT_PLANNER):
        super().__init__("decision_maker")

        self.publisher = self.create_publisher(publisher_msg, publishing_topic, qos_profile=qos_publisher)
        self.create_subscription(PoseStamped, "/goal_pose", self.designPathFor, 10)
        self.pathPublisher = self.create_publisher(Path, '/designedPath', 10)

        publishing_period = 1.0 / rate

        # Goal arrival radius (meters)
        self.reachThreshold = 0.10

        # Use the Lab 3 EKF localizer (switch to rawSensors if testing raw /odom)
        self.localizer = localization(kalmanFilter, dt=publishing_period)

        if motion_type == POINT_PLANNER:
            self.controller = controller(klp=0.2, klv=0.5, kap=0.8, kav=0.6)
            self.planner = planner(POINT_PLANNER)

        elif motion_type == TRAJECTORY_PLANNER:
            self.controller = trajectoryController(
                klp=0.2,
                klv=0.0,
                kli=0.0,
                kap=0.8,
                kav=0.2,
                kai=0.0,
                lookAhead=0.30
            )
            self.planner = planner(TRAJECTORY_PLANNER)

        else:
            print("Error! you don't have this type of planner", file=sys.stderr)

        self.goal = None
        self.create_timer(publishing_period, self.timerCallback)

        print("waiting for your input position, use 2D nav goal in rviz2")

    # Callback for RViz2 2D Goal Pose
    def designPathFor(self, msg: PoseStamped):
        # Stop the robot before planning a new path
        self.publisher.publish(Twist())
        self.goal = None

        spin_once(self.localizer, timeout_sec=0.1)

        if self.localizer.getPose() is None:
            print("Waiting for odometry/IMU messages...")
            return

        current_pose = self.localizer.getPose()
        start = [current_pose[0], current_pose[1]]
        destination = [msg.pose.position.x, msg.pose.position.y]

        self.goal = self.planner.plan(start, destination)

        if not self.goal:
            print("No valid path found.")
            self.goal = None
            return

        print("Start position:", start)
        print("Goal position:", destination)

        if isinstance(self.controller, trajectoryController):
            print("Number of waypoints:", len(self.goal))
            self.publishPathOnRviz2(self.goal)

        print("Starting navigation...")

    def timerCallback(self):
        spin_once(self.localizer, timeout_sec=0.01)

        if self.localizer.getPose() is None:
            print("waiting for odom/imu msgs ....")
            return

        vel_msg = Twist()

        if self.goal is None:
            return

        if isinstance(self.goal, list):
            reached_goal = calculate_linear_error(self.localizer.getPose(), self.goal[-1]) < self.reachThreshold
        else:
            reached_goal = calculate_linear_error(self.localizer.getPose(), self.goal) < self.reachThreshold

        if reached_goal:
            print("reached goal")
            self.publisher.publish(vel_msg)

            self.controller.PID_angular.logger.save_log()
            self.controller.PID_linear.logger.save_log()
            self.localizer.loc_logger.save_log()

            self.goal = None
            print("waiting for the new position input, use 2D nav goal on map")
            return

        velocity, yaw_rate = self.controller.vel_request(
            self.localizer.getPose(), self.goal, True
        )

        # Symmetric speed limits
        velocity = max(0.0, min(0.18, velocity))
        yaw_rate = max(-0.5, min(0.5, yaw_rate))

        # Pivot in place only for large heading errors so diagonal staircases stay smooth
        if isinstance(self.controller, trajectoryController):
            target = self.controller.lookFarFor(
                self.localizer.getPose(),
                self.goal
            )
            heading_error = calculate_angular_error(
                self.localizer.getPose(),
                target
            )
            if abs(heading_error) > 0.45:
                velocity = 0.0

        vel_msg.linear.x = velocity
        vel_msg.angular.z = yaw_rate

        self.publisher.publish(vel_msg)
        self.publishPathOnRviz2(self.goal)

    def publishPathOnRviz2(self, path):
        Path_ = Path()
        Path_.header.frame_id = "map"
        Path_.header.stamp = self.get_clock().now().to_msg()

        for point in path:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = 0.0
            pose.pose.orientation.w = 1.0
            Path_.poses.append(pose)

        self.pathPublisher.publish(Path_)


def main(args=None):
    init()

    if args.motion == "point":
        DM = decision_maker(Twist, "/cmd_vel", 10, motion_type=POINT_PLANNER)
    elif args.motion == "trajectory":
        DM = decision_maker(Twist, "/cmd_vel", 10, motion_type=TRAJECTORY_PLANNER)
    else:
        print("invalid motion type", file=sys.stderr)
        return

    try:
        spin(DM)
    except SystemExit:
        print(f"reached there successfully {DM.localizer.pose}")


if __name__ == "__main__":
    argParser = argparse.ArgumentParser(description="point or trajectory")
    argParser.add_argument("--motion", type=str, default="trajectory")
    args = argParser.parse_args()

    main(args)