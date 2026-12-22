#!/usr/bin/env python3
"""
Publish made-up PredictedObjects, to try the behavior planner without perception.

Every object is a cylinder that waits at its start position until the robot comes within
`trigger_distance` (0: starts at once), stays there `hold_time` seconds more, and then moves at its
constant velocity. After `travel_distance` metres it disappears. An object with zero velocity never
leaves.

    ros2 run amphix_behavior_planner fake_objects_publisher.py --ros-args \
        -p "objects:=[2.0, -3.0, 1.0,  0.0, 0.4, 0.0,  0.3]" -p trigger_distance:=5.0
"""

import math
import uuid

from autoware_perception_msgs.msg import (
    ObjectClassification, PredictedObject, PredictedObjects, PredictedPath, Shape)
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from unique_identifier_msgs.msg import UUID

FIELDS = 7  # x, y, z, vx, vy, vz, radius


class FakeObject:

    def __init__(self, values):
        self.start = values[0:3]
        self.velocity = values[3:6]
        self.radius = values[6]
        self.speed = math.hypot(*self.velocity)
        self.uuid = UUID(uuid=list(uuid.uuid4().bytes))
        self.triggered_at = None

    def moving_time(self, now, hold_time):
        """Seconds since the object set off; 0 while it waits."""
        if self.triggered_at is None:
            return 0.0
        return max(0.0, now - self.triggered_at - hold_time)

    def position(self, moving_time):
        return [p + v * moving_time for p, v in zip(self.start, self.velocity)]


class FakeObjectsPublisher(Node):

    def __init__(self):
        super().__init__('fake_objects_publisher')
        values = list(self.declare_parameter(
            'objects', [2.0, -3.0, 1.0, 0.0, 0.4, 0.0, 0.3]).value)
        if not values or len(values) % FIELDS:
            raise ValueError(f'objects needs {FIELDS} numbers per object: x y z vx vy vz radius')
        self.objects = [
            FakeObject(values[i:i + FIELDS]) for i in range(0, len(values), FIELDS)]
        self.frame_id = self.declare_parameter('frame_id', 'world').value
        self.trigger_distance = self.declare_parameter('trigger_distance', 5.0).value
        self.hold_time = self.declare_parameter('hold_time', 0.0).value
        self.travel_distance = self.declare_parameter('travel_distance', 8.0).value
        self.horizon = self.declare_parameter('prediction_horizon', 8.0).value
        rate = self.declare_parameter('rate', 10.0).value

        self.robot = None
        self.create_subscription(Odometry, 'odom', self.on_odometry, 10)
        self.publisher = self.create_publisher(PredictedObjects, 'objects', 10)
        self.create_timer(1.0 / rate, self.on_timer)

    def on_odometry(self, msg):
        p = msg.pose.pose.position
        self.robot = [p.x, p.y, p.z]

    def on_timer(self):
        stamp = self.get_clock().now()
        now = stamp.nanoseconds * 1e-9
        msg = PredictedObjects()
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = self.frame_id
        for obj in self.objects:
            if obj.triggered_at is None and (
                    self.trigger_distance <= 0.0 or
                    (self.robot and math.dist(self.robot, obj.start) < self.trigger_distance)):
                obj.triggered_at = now
                self.get_logger().info(f'object at {obj.start} triggered')
            moving_time = obj.moving_time(now, self.hold_time)
            if obj.speed * moving_time <= self.travel_distance:
                msg.objects.append(self.to_message(obj, moving_time))
        self.publisher.publish(msg)

    def to_message(self, obj, moving_time):
        out = PredictedObject()
        out.object_id = obj.uuid
        out.existence_probability = 1.0
        out.classification = [
            ObjectClassification(label=ObjectClassification.UNKNOWN, probability=1.0)]
        out.shape.type = Shape.CYLINDER
        out.shape.dimensions.x = out.shape.dimensions.y = 2.0 * obj.radius
        out.shape.dimensions.z = 2.0 * obj.radius

        kinematics = out.kinematics
        x, y, z = obj.position(moving_time)
        pose = kinematics.initial_pose_with_covariance.pose
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.w = 1.0  # the twist is in the object frame, here parallel to the world's
        if moving_time > 0.0:
            linear = kinematics.initial_twist_with_covariance.twist.linear
            linear.x, linear.y, linear.z = obj.velocity
        if obj.speed > 0.0:
            # Also while it waits: that it may set off is what the planner has to reckon with.
            step = 0.5
            path = PredictedPath(confidence=1.0)
            path.time_step = Duration(sec=0, nanosec=int(step * 1e9))
            for i in range(int(self.horizon / step) + 1):
                p = Pose()
                p.position.x, p.position.y, p.position.z = obj.position(moving_time + i * step)
                p.orientation.w = 1.0
                path.path.append(p)
            kinematics.predicted_paths = [path]
        return out


def main():
    rclpy.init()
    node = FakeObjectsPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
