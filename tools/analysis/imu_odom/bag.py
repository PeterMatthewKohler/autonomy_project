"""Load time-stamped IMU and odometry samples from a ROS 2 bag."""

from dataclasses import dataclass, field
from pathlib import Path


@dataclass
class ImuSample:
    timestamp_ns: int
    angular_velocity_z: float
    ax: float
    ay: float
    az: float


@dataclass
class OdomSample:
    timestamp_ns: int
    yaw: float


@dataclass
class BagSamples:
    imu: list[ImuSample] = field(default_factory=list)
    odom: list[OdomSample] = field(default_factory=list)
    imu_frames: set[str] = field(default_factory=set)
    odom_frames: set[tuple[str, str]] = field(default_factory=set)


def read_bag(
    bag: Path, imu_topic: str, odom_topic: str, storage_id: str
) -> BagSamples:
    # Lazy imports keep --help usable outside a ROS shell.
    try:
        import rosbag2_py
        from nav_msgs.msg import Odometry
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Imu
    except ImportError as exc:
        raise RuntimeError(
            "ROS 2 Python imports failed. Source your ROS 2 setup.bash and use "
            f"its compatible Python interpreter.\n{exc}"
        ) from exc

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    topics = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    expected = {imu_topic: "sensor_msgs/msg/Imu", odom_topic: "nav_msgs/msg/Odometry"}
    for topic, message_type in expected.items():
        if topics.get(topic) != message_type:
            raise ValueError(
                f"{bag}: expected {topic} with type {message_type}; "
                f"found {topics.get(topic, 'no such topic')}. "
                "Check your topic arguments or record a bag containing both "
                f"{imu_topic} and {odom_topic}."
            )

    try:
        from tf_transformations import euler_from_quaternion
    except ImportError as exc:
        raise RuntimeError(
            "The quaternion helper tf_transformations is missing. On ROS 2 "
            "Humble, install ros-humble-tf-transformations and source setup.bash."
        ) from exc

    reader.set_filter(rosbag2_py.StorageFilter(topics=[imu_topic, odom_topic]))
    samples = BagSamples()
    while reader.has_next():
        topic, serialized_data, _bag_timestamp_ns = reader.read_next()
        message_type = Imu if topic == imu_topic else Odometry
        message = deserialize_message(serialized_data, message_type)
        stamp = message.header.stamp
        # Use measurement timestamps consistently, never bag receipt timestamps.
        timestamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if topic == imu_topic:
            acceleration = message.linear_acceleration
            samples.imu.append(
                ImuSample(
                    timestamp_ns,
                    message.angular_velocity.z,
                    acceleration.x,
                    acceleration.y,
                    acceleration.z,
                )
            )
            samples.imu_frames.add(message.header.frame_id)
        else:
            q = message.pose.pose.orientation
            # tf expects quaternion components in x, y, z, w order.
            _roll, _pitch, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
            samples.odom.append(OdomSample(timestamp_ns, yaw))
            samples.odom_frames.add((message.header.frame_id, message.child_frame_id))

    for topic, values in ((imu_topic, samples.imu), (odom_topic, samples.odom)):
        if not values:
            raise ValueError(f"{bag}: no messages found on {topic}; check ros2 bag info.")
    return samples
