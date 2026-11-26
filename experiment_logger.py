"""Record one goal, planned path, and actual odometry per Lab 4 trial."""
import argparse
import csv
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def path_length(points):
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


class ExperimentLogger(Node):
    def __init__(self, folder, heuristic):
        super().__init__('lab4_experiment_logger')
        self.folder = folder
        self.heuristic = heuristic
        self.latest = None
        self.goal = None
        self.goal_frame = ''
        self.odom_frame = ''
        self.plan = []
        self.pending_plan = None
        self.actual = []
        self.t0 = None
        self.extra_goals = 0
        self.path_changes = 0
        self.file = (folder / 'trajectory.csv').open('x', newline='')
        self.writer = csv.writer(self.file)
        self.writer.writerow(['time_s', 'x', 'y', 'yaw_rad'])
        self.file.flush()
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(RosPath, '/designedPath', self.on_path, 10)
        self.get_logger().info('Waiting for odometry. Send ONE goal after Ready appears.')

    def on_odom(self, msg):
        self.odom_frame = msg.header.frame_id
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        first = self.latest is None
        self.latest = (stamp, p.x, p.y, yaw)
        if first:
            self.get_logger().info(f'Ready: odom ({p.x:.3f}, {p.y:.3f})')
        if self.goal is not None:
            self.record(self.latest)

    def record(self, sample):
        stamp, x, y, yaw = sample
        if self.t0 is None:
            self.t0 = stamp
        if self.actual and stamp <= self.actual[-1][0]:
            return
        self.actual.append((stamp, x, y))
        self.writer.writerow([stamp-self.t0, x, y, yaw])
        self.file.flush()

    def on_goal(self, msg):
        if self.goal is not None:
            self.extra_goals += 1
            self.get_logger().warning('Extra goal received! Use a new trial for each goal.')
            return
        p = msg.pose.position
        self.goal = (p.x, p.y)
        self.goal_frame = msg.header.frame_id
        with (self.folder / 'goal.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['x', 'y', 'frame'])
            w.writerow([p.x, p.y, self.goal_frame])
        if self.latest is not None:
            self.record(self.latest)
        if self.pending_plan is not None:
            self.save_plan(*self.pending_plan)
            self.pending_plan = None
        self.get_logger().info(f'Goal recorded: ({p.x:.3f}, {p.y:.3f})')

    def on_path(self, msg):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not points:
            return
        if self.goal is None:
            # Separate ROS topics can arrive out of order. Start this logger
            # only when the previous navigation run has finished.
            self.pending_plan = (points, msg.header.frame_id)
            return
        self.save_plan(points, msg.header.frame_id)

    def save_plan(self, points, frame):
        if self.plan:
            if points != self.plan:
                self.path_changes += 1
            return  # retain the first planned path for this trial
        self.plan = points
        self.plan_frame = frame
        with (self.folder / 'planned_path.csv').open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['index', 'x', 'y'])
            w.writerows((i, x, y) for i, (x, y) in enumerate(points))
        self.get_logger().info(f'Planned path saved: {len(points)} waypoints')

    def finish(self):
        self.file.close()
        start = self.actual[0][1:] if self.actual else None
        end = self.actual[-1][1:] if self.actual else None
        error = distance(end, self.goal) if end and self.goal else None
        path_error = distance(end, self.plan[-1]) if end and self.plan else None
        data = dict(heuristic=self.heuristic, start_x=start[0] if start else None,
                    start_y=start[1] if start else None,
                    goal_x=self.goal[0] if self.goal else None,
                    goal_y=self.goal[1] if self.goal else None,
                    final_x=end[0] if end else None, final_y=end[1] if end else None,
                    planned_waypoints=len(self.plan),
                    planned_length_m=path_length(self.plan) if self.plan else None,
                    actual_length_m=path_length([p[1:] for p in self.actual]) if self.actual else None,
                    final_goal_error_m=error, final_waypoint_error_m=path_error,
                    within_goal_0_10m=int(error <= 0.10) if error is not None else None,
                    recorded_duration_s=self.actual[-1][0]-self.actual[0][0] if self.actual else None,
                    odom_frame=self.odom_frame, goal_frame=self.goal_frame,
                    plan_frame=getattr(self, 'plan_frame', ''),
                    extra_goals=self.extra_goals, changed_path_messages=self.path_changes)
        with (self.folder / 'summary.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(data))
            w.writeheader()
            w.writerow(data)
        print(f'Saved trial in {self.folder}. Final goal error: {error}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--heuristic', required=True, choices=('manhattan', 'euclidean'))
    parser.add_argument('--trial', required=True)
    args = parser.parse_args()
    if Path(args.trial).name != args.trial or args.trial in ('.', '..'):
        parser.error('Use a simple trial name')
    folder = Path('lab4_results') / args.trial
    folder.mkdir(parents=True, exist_ok=True)
    if any((folder / name).exists() for name in ('trajectory.csv', 'goal.csv', 'planned_path.csv', 'summary.csv')):
        parser.error('Trial data already exists. Use a new trial name.')
    rclpy.init(args=[])
    node = ExperimentLogger(folder, args.heuristic)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
