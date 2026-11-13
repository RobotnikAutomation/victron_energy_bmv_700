"""ROS 2 node for a VE.Direct battery monitor."""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from .battery import populate
from .protocol import FrameParser
from .serial_port import SerialPort


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__('victron_energy_bmv_700')
        self.declare_parameter('port', '/dev/ttyUSB_BATTERY')
        self.declare_parameter('design_capacity', 50.0)
        self.declare_parameter('data_timeout', 5.0)
        self.port = self.get_parameter('port').value
        self.design_capacity = float(self.get_parameter('design_capacity').value)
        self.data_timeout = float(self.get_parameter('data_timeout').value)
        if not self.port or not math.isfinite(self.design_capacity) or self.design_capacity <= 0 or not math.isfinite(self.data_timeout) or self.data_timeout <= 0:
            raise ValueError('port must be nonempty; design_capacity and data_timeout must be positive and finite')
        self.publisher = self.create_publisher(BatteryState, '~/status', 10)
        self.parser = FrameParser()
        self.serial = None
        self.fields = {}
        self.last_valid = None
        self.next_retry = 0.0
        self.opened_at = None
        self.wait_reported = False
        self.stale = True
        self.create_timer(0.05, self.poll)

    def disconnect(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None
        self.parser.reset()
        self.fields.clear()
        self.last_valid = None
        self.next_retry = time.monotonic() + 2.0
        self.mark_stale()

    def mark_stale(self):
        if not self.stale:
            self.get_logger().warning('Battery data unavailable or stale')
            msg = populate(BatteryState(), {}, self.design_capacity)
            msg.present = False
            msg.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(msg)
            self.stale = True
        self.fields.clear()

    def poll(self):
        now = time.monotonic()
        if self.serial is None:
            if now < self.next_retry:
                return
            try:
                self.serial = SerialPort(self.port)
                self.opened_at = now
                self.wait_reported = False
                self.get_logger().info('Opened serial port {}'.format(self.port))
                self.next_retry = now + 2.0
            except (OSError, ValueError) as exc:
                self.get_logger().warning('Cannot open serial port {}: {}'.format(self.port, exc))
                self.next_retry = now + 2.0
                return
        try:
            data = self.serial.read()
            if data == b'':
                raise OSError('serial port disconnected')
            if data:
                for block in self.parser.feed(data):
                    self.fields.update(block)
                    self.last_valid = now
                    if self.stale:
                        self.get_logger().info('Receiving valid battery data')
                    self.stale = False
                    msg = populate(BatteryState(), self.fields, self.design_capacity)
                    msg.header.stamp = self.get_clock().now().to_msg()
                    self.publisher.publish(msg)
        except OSError as exc:
            self.get_logger().warning('Serial read failed: {}'.format(exc))
            self.disconnect()
            return
        if (self.last_valid is None and self.stale and not self.wait_reported
                and self.opened_at is not None and now - self.opened_at > self.data_timeout):
            self.get_logger().warning('No valid battery data received within the timeout')
            msg = populate(BatteryState(), {}, self.design_capacity)
            msg.present = False
            msg.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(msg)
            self.wait_reported = True
        if self.last_valid is not None and now - self.last_valid > self.data_timeout:
            self.mark_stale()
            self.last_valid = None
            self.wait_reported = True
            self.parser.reset()

    def destroy_node(self):
        if self.serial is not None:
            self.serial.close()
            self.serial = None
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BatteryMonitor()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
