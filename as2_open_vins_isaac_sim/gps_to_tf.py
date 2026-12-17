"""Convert WGS84 GPS fixes into a local ENU transform and a bounded path."""

from collections import deque
from math import cos, isfinite, radians, sin, sqrt

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix, NavSatStatus
from tf2_ros import TransformBroadcaster


def valid_coordinates(latitude, longitude, altitude):
    """Require finite WGS84 coordinates, including ellipsoid altitude."""
    return (
        all(isfinite(v) for v in (latitude, longitude, altitude))
        and -90.0 <= latitude <= 90.0
        and -180.0 <= longitude <= 180.0
    )


def geodetic_to_ecef(latitude, longitude, altitude):
    """Convert degrees and ellipsoid metres to WGS84 ECEF metres."""
    lat, lon = radians(latitude), radians(longitude)
    eccentricity_squared = 6.6943799901413165e-3
    radius = 6378137.0 / sqrt(1.0 - eccentricity_squared * sin(lat) ** 2)
    return (
        (radius + altitude) * cos(lat) * cos(lon),
        (radius + altitude) * cos(lat) * sin(lon),
        (radius * (1.0 - eccentricity_squared) + altitude) * sin(lat),
    )


class LocalENU:
    """Keep a fixed geodetic origin and rotate ECEF differences into ENU."""

    def __init__(self, latitude, longitude, altitude):
        self.origin = geodetic_to_ecef(latitude, longitude, altitude)
        lat, lon = radians(latitude), radians(longitude)
        self.rotation = (
            (-sin(lon), cos(lon), 0.0),
            (-sin(lat) * cos(lon), -sin(lat) * sin(lon), cos(lat)),
            (cos(lat) * cos(lon), cos(lat) * sin(lon), sin(lat)),
        )

    def position(self, latitude, longitude, altitude):
        """Return east, north and up relative to the fixed origin."""
        ecef = geodetic_to_ecef(latitude, longitude, altitude)
        delta = tuple(value - origin for value, origin in zip(ecef, self.origin))
        return tuple(sum(a * b for a, b in zip(row, delta)) for row in self.rotation)


class GpsToTF(Node):
    """Publish GPS position only; orientation remains ENU identity."""

    def __init__(self):
        super().__init__('gps_to_tf')
        namespace = self.get_namespace().strip('/')
        prefix = namespace + '/' if namespace else ''
        self.frame = self.declare_parameter(
            'reference_frame', prefix + 'gps_enu').value
        self.child = self.declare_parameter(
            'child_frame', prefix + 'gps_link').value
        self.first_fix_origin = self.declare_parameter('use_first_fix', True).value
        self.datum = tuple(self.declare_parameter(name, 0.0).value for name in (
            'origin_latitude', 'origin_longitude', 'origin_altitude'))
        max_poses = self.declare_parameter('max_path_poses', 10000).value
        if (not self.frame or not self.child or self.frame == self.child
                or self.frame.startswith('/') or self.child.startswith('/')):
            raise ValueError('TF frames must be distinct, nonempty and have no leading slash')
        if max_poses < 1:
            raise ValueError('max_path_poses must be positive')
        if not self.first_fix_origin and not valid_coordinates(*self.datum):
            raise ValueError('Invalid configured GPS origin')
        self.poses = deque(maxlen=max_poses)
        self.converter = None if self.first_fix_origin else LocalENU(*self.datum)
        self.last_stamp_ns = None
        self.last_clock_ns = None
        self.broadcaster = TransformBroadcaster(self)
        self.path_publisher = self.create_publisher(
            Path, 'path_gps', QoSProfile(
                depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.subscription = self.create_subscription(
            NavSatFix, 'sensors/gps', self.on_fix, qos_profile_sensor_data)
        self.get_logger().info(
            f'GPS TF: {self.frame} -> {self.child}; waiting for valid GPS fixes')

    def on_fix(self, fix):
        """Use measurement timestamps for both TF and path poses."""
        if (fix.status.status < NavSatStatus.STATUS_FIX
                or not valid_coordinates(fix.latitude, fix.longitude, fix.altitude)):
            return
        now_ns = self.get_clock().now().nanoseconds
        if self.last_clock_ns is not None and now_ns < self.last_clock_ns:
            self.poses.clear()
            self.last_stamp_ns = None
            self.converter = None if self.first_fix_origin else LocalENU(*self.datum)
            self.get_logger().info('Clock moved backwards; GPS path and origin reset')
        self.last_clock_ns = now_ns
        stamp_ns = fix.header.stamp.sec * 1000000000 + fix.header.stamp.nanosec
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            return
        if self.converter is None:
            self.converter = LocalENU(fix.latitude, fix.longitude, fix.altitude)
            self.get_logger().info(
                f'GPS ENU origin: {fix.latitude}, {fix.longitude}, {fix.altitude} m')
        east, north, up = self.converter.position(
            fix.latitude, fix.longitude, fix.altitude)
        transform = TransformStamped()
        transform.header.stamp = fix.header.stamp
        transform.header.frame_id = self.frame
        transform.child_frame_id = self.child
        transform.transform.translation.x = east
        transform.transform.translation.y = north
        transform.transform.translation.z = up
        transform.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(transform)

        pose = PoseStamped()
        pose.header = transform.header
        pose.pose.position.x = east
        pose.pose.position.y = north
        pose.pose.position.z = up
        pose.pose.orientation.w = 1.0
        self.poses.append(pose)
        path = Path()
        path.header = transform.header
        path.poses = list(self.poses)
        self.path_publisher.publish(path)
        self.last_stamp_ns = stamp_ns


def main(args=None):
    """Run the GPS visualization bridge."""
    rclpy.init(args=args)
    node = None
    try:
        node = GpsToTF()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
