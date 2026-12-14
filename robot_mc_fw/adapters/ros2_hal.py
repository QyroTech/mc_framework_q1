# -*- coding: utf-8 -*-
"""
ROS2 Hardware Abstraction Layer
Maps to C++ src/adapters/ros2_hal.cpp
"""
import time
from typing import Optional, Callable

import numpy as np
from loguru import logger

from ..common.hal_interface import HalInterface
from ..common.sensor_buffer import SensorBuffer
from ..common.config_types import RobotConfig
from ..entities.types import JointState, ImuState, MAX_JOINTS

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from aimdk_msgs.msg import JointCommandArray, JointCommand, JointStateArray
    from sensor_msgs.msg import Imu
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    Node = object


class Ros2Hal(HalInterface):
    """
    ROS2-based Hardware Abstraction Layer.

    Provides:
    - Sensor data via SensorBuffer (JointState, ImuState)
    - Command publishing via ROS2 publisher
    - spin_once() for ROS2 callbacks
    """

    def __init__(self, robot_cfg: RobotConfig):
        if not ROS2_AVAILABLE:
            raise RuntimeError("ROS2 (rclpy) is not available")

        self._cfg = robot_cfg
        self._node: Optional[Node] = None
        self._executor: Optional[SingleThreadedExecutor] = None

        # Sensor buffers (triple-buffered)
        self._joint_state_buffer = SensorBuffer(JointState())
        self._imu_state_buffer = SensorBuffer(ImuState())

        # Pre-allocated write-side objects for callbacks (avoid alloc in hot path)
        self._js_write = JointState()
        self._imu_write = ImuState()

        # State tracking
        self._joint_state_received = False
        self._imu_state_received = False

        # Publisher
        self._joint_cmd_pub = None
        self._publish_lock = False
        self._publish_blocked_count = 0

        # Cached command for zero-alloc publishing
        self._cached_cmd_msg = None
        self._cached_joint_names = []
        self._cached_count = 0

        # Cmd_vel subscription
        self._cmd_vel_sub = None
        self._cmd_vel_callback: Optional[Callable] = None

        self._init_ros2()

    def _init_ros2(self):
        """Initialize ROS2 node and pub/sub."""
        # Disable rclpy's own SIGINT/SIGTERM handler so our Python signal_handler
        # controls shutdown order.
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self._node = Node("mc_framework_q1")

        # QoS profile for real-time control
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Joint state subscriber
        self._node.create_subscription(
            JointStateArray,
            self._cfg.joint_state_topic,
            self._joint_state_callback,
            qos_profile
        )

        # IMU subscriber
        self._node.create_subscription(
            Imu,
            self._cfg.imu_topic,
            self._imu_callback,
            qos_profile
        )

        # Joint command publisher
        self._joint_cmd_pub = self._node.create_publisher(
            JointCommandArray,
            self._cfg.joint_command_topic,
            qos_profile
        )

        # Executor
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)

        logger.info(f"Ros2Hal initialized: {self._cfg.robot_name}")
        logger.info(f"  Joint cmd topic: {self._cfg.joint_command_topic}")
        logger.info(f"  Joint state topic: {self._cfg.joint_state_topic}")
        logger.info(f"  IMU topic: {self._cfg.imu_topic}")

    def _joint_state_callback(self, msg: JointStateArray):
        """ROS2 callback: write JointState to sensor buffer (zero-alloc)."""
        js = self._js_write
        n = min(len(msg.joints), MAX_JOINTS)
        js.count = n
        js.timestamp_ns = time.time_ns()

        for i in range(n):
            joint = msg.joints[i]
            js.name[i] = joint.name
            js.position[i] = joint.position
            js.velocity[i] = joint.velocity
            js.effort[i] = joint.effort

        self._joint_state_buffer.write(js)
        self._joint_state_received = True

    def _imu_callback(self, msg: Imu):
        """ROS2 callback: write ImuState to sensor buffer (zero-alloc)."""
        imu = self._imu_write
        imu.orientation[0] = msg.orientation.w
        imu.orientation[1] = msg.orientation.x
        imu.orientation[2] = msg.orientation.y
        imu.orientation[3] = msg.orientation.z
        imu.angular_velocity[0] = msg.angular_velocity.x
        imu.angular_velocity[1] = msg.angular_velocity.y
        imu.angular_velocity[2] = msg.angular_velocity.z
        imu.linear_acceleration[0] = msg.linear_acceleration.x
        imu.linear_acceleration[1] = msg.linear_acceleration.y
        imu.linear_acceleration[2] = msg.linear_acceleration.z
        imu.timestamp_ns = time.time_ns()

        self._imu_state_buffer.write(imu)
        self._imu_state_received = True

    def publish_command(self, pos, kp, kd, count: int, effort=None):
        """Publish joint command via ROS2 (zero-alloc in hot path).

        pos, kp, kd, effort: numpy arrays or list-like with at least `count` elements.
        """
        if self._publish_lock:
            logger.warning(f"publish_command BLOCKED: _publish_lock=True, count={count}")
            return

        # Create or resize cached message (rare path — only on first call or count change)
        if self._cached_cmd_msg is None or self._cached_count != count:
            self._cached_cmd_msg = JointCommandArray()
            self._cached_joint_names = list(self._cfg.joint_order[:count])
            self._cached_count = count

            for i in range(count):
                jc = JointCommand()
                jc.name = self._cached_joint_names[i] if i < len(self._cached_joint_names) else f"joint_{i}"
                self._cached_cmd_msg.joints.append(jc)

        # Update cached message fields (hot path — no allocation)
        has_effort = effort is not None
        for i in range(count):
            jc = self._cached_cmd_msg.joints[i]
            jc.position = float(pos[i])
            jc.stiffness = float(kp[i])
            jc.damping = float(kd[i])
            jc.velocity = 0.0
            jc.effort = float(effort[i]) if has_effort else 0.0

        self._joint_cmd_pub.publish(self._cached_cmd_msg)

    def spin_once(self, timeout_sec: float = 0.0):
        """Spin ROS2 callbacks once."""
        if self._executor:
            self._executor.spin_once(timeout_sec=timeout_sec)

    def wait_for_state(self, timeout_ms: int = 5000) -> bool:
        """Block until first JointState and ImuState arrive."""
        logger.info("Waiting for first sensor data...")
        start = time.monotonic()
        deadline = start + timeout_ms / 1000.0

        while time.monotonic() < deadline:
            if self._joint_state_received and self._imu_state_received:
                logger.info(f"Sensor data received after {(time.monotonic() - start) * 1000:.1f}ms")
                return True
            self.spin_once(timeout_sec=0.01)

        logger.warning(f"Timeout waiting for sensor data after {timeout_ms}ms")
        return False

    def joint_state_buffer(self) -> SensorBuffer:
        return self._joint_state_buffer

    def imu_state_buffer(self) -> SensorBuffer:
        return self._imu_state_buffer

    def joint_command_topic(self) -> str:
        return self._cfg.joint_command_topic

    def joint_state_topic(self) -> str:
        return self._cfg.joint_state_topic

    def imu_topic(self) -> str:
        return self._cfg.imu_topic

    def subscribe_cmd_vel(self, topic: str, cb: Callable):
        """Subscribe to velocity commands."""
        try:
            from geometry_msgs.msg import Twist
            self._cmd_vel_callback = cb
            self._cmd_vel_sub = self._node.create_subscription(
                Twist, topic, self._cmd_vel_cb, 10
            )
            logger.info(f"Subscribed to cmd_vel: {topic}")
        except ImportError:
            logger.warning("geometry_msgs not available, cmd_vel subscription skipped")

    def _cmd_vel_cb(self, msg):
        if self._cmd_vel_callback:
            self._cmd_vel_callback(msg.linear.x, msg.linear.y, msg.angular.z)

    def pause_command_publisher(self):
        """Pause publishing (McCoreBridgeRunner uses this)."""
        self._publish_lock = True
        logger.info("Command publisher paused")

    def resume_command_publisher(self):
        """Resume publishing."""
        self._publish_lock = False
        logger.info("Command publisher resumed")

    def is_publish_paused(self) -> bool:
        return self._publish_lock

    def shutdown(self):
        """Shutdown ROS2 node."""
        if self._node:
            self._node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        logger.info("Ros2Hal shutdown")
