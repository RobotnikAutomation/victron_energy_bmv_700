import math
import os
import pty

import rclpy
from rclpy.parameter import Parameter

from victron_energy_bmv_700.node import BatteryMonitor
from test_protocol import frame


def test_node_pty_reconnect_and_stale(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    master, slave = pty.openpty()
    path = tmp_path / 'battery'
    path.symlink_to(os.ttyname(slave))
    rclpy.init(args=['--ros-args', '-p', 'port:=' + str(path), '-p', 'data_timeout:=0.1'])
    node = BatteryMonitor()
    messages = []
    class Publisher:
        def publish(self, message):
            messages.append(message)
    node.publisher = Publisher()
    try:
        node.poll()
        os.write(master, frame({'V': '12500', 'I': '-3000', 'SOC': '500'}))
        node.poll()
        assert messages[-1].present and messages[-1].voltage == 12.5
        node.last_valid -= 1
        node.poll()
        assert not messages[-1].present and math.isnan(messages[-1].voltage)
        os.write(master, frame({'V': '13000'}))
        node.poll()
        assert messages[-1].present and messages[-1].voltage == 13.0
        assert math.isnan(messages[-1].current)
        os.close(master)
        master = None
        node.poll()
        assert not messages[-1].present and node.serial is None
        os.close(slave)
        master, slave = pty.openpty()
        path.unlink()
        path.symlink_to(os.ttyname(slave))
        node.next_retry = 0
        node.poll()
        os.write(master, frame({'V': '14000'}))
        node.poll()
        assert messages[-1].present and messages[-1].voltage == 14.0
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if master is not None:
            os.close(master)
        os.close(slave)
