"""ASM V5 publisher for three BRT encoders sharing one RS485 bus."""
import fcntl
import math
import os
import re
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from .brt_rs485_encoder import EncoderClient


class SharedBusNode(Node):
    def __init__(self):
        super().__init__('brt_encoder_shared_bus')
        defaults = {
            'port': '/dev/serial/by-path/pci-0000:00:14.0-usb-0:2:1.0-port0',
            'baudrate': 115200, 'timeout': 0.02, 'publish_rate_hz': 20.0,
            'addresses': [1, 2, 3], 'resolution': 4096,
            'position_signs': [1.0, -1.0, 1.0],
            'offsets': [0.0, 0.0, 0.0],
            'linear_metres_per_count': 1.5 / 98304.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.port = str(self.get_parameter('port').value)
        self.addresses = list(self.get_parameter('addresses').value)
        self.signs = list(self.get_parameter('position_signs').value)
        self.offsets = list(self.get_parameter('offsets').value)
        self.resolution = int(self.get_parameter('resolution').value)
        rate = float(self.get_parameter('publish_rate_hz').value)
        if (len(self.addresses) != 3 or len(set(self.addresses)) != 3 or
                any(not 1 <= x <= 247 for x in self.addresses) or
                len(self.signs) != 3 or len(self.offsets) != 3 or
                self.resolution <= 0 or rate <= 0):
            raise ValueError('Invalid shared bus configuration')
        self.linear_metres_per_count = float(self.get_parameter('linear_metres_per_count').value)
        if not math.isfinite(self.linear_metres_per_count) or self.linear_metres_per_count <= 0:
            raise ValueError('linear_metres_per_count must be finite and positive')
        self.client = EncoderClient(self.port, baudrate=int(self.get_parameter('baudrate').value),
                                    timeout=float(self.get_parameter('timeout').value))
        self.pubs = [self.create_publisher(JointState, f'encoder{i}/joint_state', 10)
                     for i in range(1, 4)]
        self.lock = None
        self.next_open = 0.0
        self.create_timer(1.0 / rate, self.poll)
        self.get_logger().info(f'V5 encoder bus: {self.port}, addresses {self.addresses}')

    def close_bus(self):
        self.client.close()
        if self.lock:
            fcntl.flock(self.lock.fileno(), fcntl.LOCK_UN)
            self.lock.close()
            self.lock = None

    def open_bus(self):
        if self.client.ser is not None and self.client.ser.is_open:
            return True
        if time.monotonic() < self.next_open:
            return False
        self.next_open = time.monotonic() + 2.0
        try:
            os.makedirs('/tmp/brt_rs485_encoder_port_locks', exist_ok=True)
            name = re.sub(r'[^A-Za-z0-9_.-]', '_', os.path.realpath(self.port).strip('/'))
            self.lock = open(f'/tmp/brt_rs485_encoder_port_locks/{name}.lock', 'a+')
            fcntl.flock(self.lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.client.open()
            self.get_logger().info('Shared encoder serial port opened')
            return True
        except Exception as exc:
            self.get_logger().error(f'Cannot open encoder bus: {exc}')
            self.close_bus()
            return False

    def poll(self):
        if not self.open_bus():
            return
        for i, address in enumerate(self.addresses):
            try:
                self.client.address = address
                raw = self.client.read_singleturn(self.resolution)['raw_value']
                if raw is None:
                    raise ValueError('No measurement')
                scale_per_count = (self.linear_metres_per_count if i == 0
                                   else 2.0 * math.pi / self.resolution)
                position = self.signs[i] * raw * scale_per_count + self.offsets[i]
                msg = JointState()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.name = [f'brt_encoder{i + 1}_joint']
                msg.position = [position]
                self.pubs[i].publish(msg)
            except Exception as exc:
                self.get_logger().error(f'Encoder address {address}: {exc}', throttle_duration_sec=5.0)
                # Reset the input buffer at the next transaction; retry all addresses.
                if self.client.ser is None or not self.client.ser.is_open:
                    self.close_bus()
                    return

    def destroy_node(self):
        self.close_bus()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SharedBusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
