#!/usr/bin/env python3
"""ROS 2 bridge node for Amiga via M4 CAN bridge.

Reads vehicle state, motor RPMs, pendant, and heartbeats from the M4
over USB serial (binary protocol), publishes to ROS topics.
Subscribes to /cmd_vel and sends control commands to the M4.

Usage:
    source /opt/ros/jazzy/setup.bash
    pip install pyserial
    ros2 run --prefix 'python3' amiga_bridge amiga_bridge_node  # or just:
    python3 amiga_bridge_node.py --ros-args -p port:=/dev/ttyACM1

Topics published:
    /amiga/vel              geometry_msgs/TwistStamped     (50Hz)
    /amiga/odom             nav_msgs/Odometry              (50Hz)
    /amiga/state            std_msgs/Int8                  (50Hz)
    /amiga/battery          std_msgs/UInt8                 (50Hz)
    /amiga/motors           std_msgs/Int16MultiArray       (50Hz)
    /amiga/pendant          geometry_msgs/Vector3Stamped   (1Hz)

TF broadcast:
    odom -> base_link                                      (50Hz)

Topics subscribed:
    /cmd_vel                geometry_msgs/Twist            -> M4 CMD
"""
import math
import threading
from struct import pack, unpack

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped, Vector3Stamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int8, Int16MultiArray, UInt8
from tf2_ros import TransformBroadcaster

import serial
from amiga_bridge.protocol import (
    MSG_VEHICLE, MSG_MOTORS, MSG_PENDANT, MSG_HEARTBEAT, MSG_CMD,
    xor_checksum, frame_encode, find_m4_data_port,
)


# --- ROS Node ---

class AmigaBridgeNode(Node):
    def __init__(self):
        super().__init__("amiga_bridge")

        # Parameters
        self.declare_parameter("port", "auto")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("state_req", 4)  # STATE_AUTO_READY by default

        port = self.get_parameter("port").value
        baud = self.get_parameter("baud").value
        self.state_req = self.get_parameter("state_req").value

        # Auto-detect M4 data port
        if port == "auto":
            port = find_m4_data_port()
            if port is None:
                self.get_logger().fatal("No M4 CAN bridge found. Check USB connection.")
                raise RuntimeError("M4 not found")
            self.get_logger().info(f"Auto-detected M4 data port: {port}")

        # Serial
        self.ser = serial.Serial(port, baud, timeout=0.005, write_timeout=0.01)
        self.rx_buf = bytearray()
        self.ser_lock = threading.Lock()
        self.get_logger().info(f"Connected to {port} @ {baud}")

        # Odometry state
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self.last_odom_time = None

        # Publishers
        self.pub_vel = self.create_publisher(TwistStamped, "/amiga/vel", 10)
        self.pub_odom = self.create_publisher(Odometry, "/amiga/odom", 10)
        self.pub_state = self.create_publisher(Int8, "/amiga/state", 10)
        self.pub_battery = self.create_publisher(UInt8, "/amiga/battery", 10)
        self.pub_motors = self.create_publisher(Int16MultiArray, "/amiga/motors", 10)
        self.pub_pendant = self.create_publisher(Vector3Stamped, "/amiga/pendant", 10)

        # TF broadcaster
        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscriber
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_callback, 10)

        # Timer: read serial at 200Hz (fast enough to keep up with 50Hz data)
        self.create_timer(0.005, self._serial_read_callback)

        # Stats
        self.msg_counts = {MSG_VEHICLE: 0, MSG_MOTORS: 0, MSG_PENDANT: 0, MSG_HEARTBEAT: 0}
        self.create_timer(5.0, self._log_stats)

        self.get_logger().info("Amiga bridge node started")

    def _cmd_vel_callback(self, msg: Twist):
        """Receive /cmd_vel and send CMD to M4."""
        speed = msg.linear.x
        ang_rate = msg.angular.z

        # If any velocity is commanded, request AUTO_ACTIVE
        if abs(speed) > 0.001 or abs(ang_rate) > 0.001:
            state_req = 5  # STATE_AUTO_ACTIVE
        else:
            state_req = self.state_req
        self.get_logger().info(f"CMD: speed={speed:.3f} ang_rate={ang_rate:.3f} state_req={state_req}")
        payload = pack("<Bhh", state_req, int(speed * 1000), int(ang_rate * 1000))
        frame = frame_encode(MSG_CMD, payload)
        try:
            with self.ser_lock:
                self.ser.write(frame)
        except serial.SerialTimeoutException:
            self.get_logger().warn("Serial write timeout - M4 data port may not be ready")

    def _serial_read_callback(self):
        """Read and parse serial data from M4."""
        with self.ser_lock:
            if self.ser.in_waiting > 0:
                self.rx_buf.extend(self.ser.read(self.ser.in_waiting))

        now = self.get_clock().now().to_msg()

        while len(self.rx_buf) >= 5:
            idx = self.rx_buf.find(b"\xAA\x55")
            if idx < 0:
                self.rx_buf.clear()
                break
            if idx > 0:
                del self.rx_buf[:idx]
            if len(self.rx_buf) < 4:
                break
            length = self.rx_buf[3]
            total = 4 + length + 1
            if len(self.rx_buf) < total:
                break
            chk = xor_checksum(self.rx_buf[2 : 4 + length])
            if chk != self.rx_buf[4 + length]:
                del self.rx_buf[:2]
                continue
            msg_type = self.rx_buf[2]
            payload = bytes(self.rx_buf[4 : 4 + length])
            del self.rx_buf[:total]

            self._dispatch(msg_type, payload, now)

    def _dispatch(self, msg_type, payload, stamp):
        if msg_type == MSG_VEHICLE and len(payload) == 8:
            self._publish_vehicle(payload, stamp)
        elif msg_type == MSG_MOTORS and len(payload) == 8:
            self._publish_motors(payload, stamp)
        elif msg_type == MSG_PENDANT and len(payload) == 8:
            self._publish_pendant(payload, stamp)
        elif msg_type == MSG_HEARTBEAT and len(payload) == 6:
            self.msg_counts[MSG_HEARTBEAT] += 1

    def _publish_vehicle(self, payload, stamp):
        state, spd, ang, pto, hbr, soc = unpack("<BhhBBB", payload)
        self.msg_counts[MSG_VEHICLE] += 1

        speed = spd / 1000.0
        ang_rate = ang / 1000.0

        # TwistStamped: measured velocity
        vel_msg = TwistStamped()
        vel_msg.header.stamp = stamp
        vel_msg.header.frame_id = "base_link"
        vel_msg.twist.linear.x = speed
        vel_msg.twist.angular.z = ang_rate
        self.pub_vel.publish(vel_msg)

        # Odometry: integrate speed + angular rate
        now = self.get_clock().now()
        if self.last_odom_time is not None:
            dt = (now - self.last_odom_time).nanoseconds / 1e9
            if dt > 0 and dt < 1.0:  # sanity: skip if gap > 1s
                self.odom_theta += ang_rate * dt
                self.odom_x += speed * math.cos(self.odom_theta) * dt
                self.odom_y += speed * math.sin(self.odom_theta) * dt
        self.last_odom_time = now

        # Quaternion from yaw
        qz = math.sin(self.odom_theta / 2.0)
        qw = math.cos(self.odom_theta / 2.0)

        # Publish Odometry
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_link"
        odom_msg.pose.pose.position.x = self.odom_x
        odom_msg.pose.pose.position.y = self.odom_y
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.twist.twist.linear.x = speed
        odom_msg.twist.twist.angular.z = ang_rate
        self.pub_odom.publish(odom_msg)

        # Broadcast TF: odom -> base_link
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.odom_x
        t.transform.translation.y = self.odom_y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        # State
        state_msg = Int8()
        state_msg.data = state
        self.pub_state.publish(state_msg)

        # Battery SOC
        bat_msg = UInt8()
        bat_msg.data = soc
        self.pub_battery.publish(bat_msg)

    def _publish_motors(self, payload, stamp):
        a, b, c, d = unpack("<hhhh", payload)
        self.msg_counts[MSG_MOTORS] += 1

        msg = Int16MultiArray()
        msg.data = [a, b, c, d]
        self.pub_motors.publish(msg)

    def _publish_pendant(self, payload, stamp):
        x, y, btn = unpack("<hhI", payload)
        self.msg_counts[MSG_PENDANT] += 1

        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.header.frame_id = "pendant"
        msg.vector.x = x / 32767.0
        msg.vector.y = y / 32767.0
        msg.vector.z = float(btn)
        self.pub_pendant.publish(msg)

    def _log_stats(self):
        self.get_logger().info(
            "RX stats: vehicle={} motors={} pendant={} heartbeat={}".format(
                self.msg_counts[MSG_VEHICLE],
                self.msg_counts[MSG_MOTORS],
                self.msg_counts[MSG_PENDANT],
                self.msg_counts[MSG_HEARTBEAT],
            )
        )

    def destroy_node(self):
        self.ser.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AmigaBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
