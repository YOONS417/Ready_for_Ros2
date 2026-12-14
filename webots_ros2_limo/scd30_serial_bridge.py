import time
import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import UInt16


class SCD30SerialBridge(Node):
    """Arduino SCD30 시리얼 출력(CO2 ppm)을 ROS 2 토픽으로 전달하는 노드."""

    def __init__(self):
        super().__init__('scd30_serial_bridge')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('poll_rate', 10.0)
        self.declare_parameter('co2_topic', '/gas/scd30/co2')
        self.declare_parameter('log_readings', True)

        self.port = str(self.get_parameter('port').value)
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        poll_rate = float(self.get_parameter('poll_rate').value)
        co2_topic = str(self.get_parameter('co2_topic').value)
        self.log_readings = bool(self.get_parameter('log_readings').value)

        self.co2_pub = self.create_publisher(UInt16, co2_topic, 10)

        self.serial_port = None
        self.rx_buffer = bytearray()
        self.next_connect_attempt = 0.0
        self.sample_count = 0
        self.timer = self.create_timer(1.0 / max(poll_rate, 1.0), self.poll_serial)

        self.get_logger().info(
            f'SCD30 serial bridge waiting for {self.port} at {self.baud_rate} baud -> {co2_topic}'
        )

    def connect_serial(self):
        try:
            self.serial_port = serial.Serial(self.port, self.baud_rate, timeout=0.1)
            self.rx_buffer.clear()
            self.get_logger().info(f'Connected to SCD30 Arduino on {self.port}')
        except serial.SerialException as exc:
            self.next_connect_attempt = time.monotonic() + 2.0
            self.get_logger().warning(f'Cannot open {self.port}: {exc}')

    def poll_serial(self):
        if self.serial_port is None:
            if time.monotonic() >= self.next_connect_attempt:
                self.connect_serial()
            if self.serial_port is None:
                return

        try:
            waiting = self.serial_port.in_waiting
            if waiting > 0:
                data = self.serial_port.read(waiting)
                if data:
                    self.rx_buffer.extend(data)
        except serial.SerialException as exc:
            self.get_logger().error(f'SCD30 serial connection lost: {exc}')
            self.close_serial()
            self.next_connect_attempt = time.monotonic() + 2.0
            return

        if len(self.rx_buffer) > 1024:
            self.rx_buffer.clear()
            return

        while b'\n' in self.rx_buffer:
            line, _, remaining = self.rx_buffer.partition(b'\n')
            self.rx_buffer = bytearray(remaining)

            try:
                decoded_line = line.decode('ascii', errors='ignore').strip()
                if decoded_line:
                    self.publish_reading(decoded_line)
            except Exception as exc:
                self.get_logger().error(f'Decode error: {exc}')

    def publish_reading(self, line: str):
        if not line.isdigit():
            self.get_logger().warning(f'SCD30 serial msg: {line}')
            return

        co2_val = int(line)
        if 0 < co2_val < 40000:
            msg = UInt16()
            msg.data = co2_val
            self.co2_pub.publish(msg)
            self.sample_count += 1
            if self.log_readings:
                self.get_logger().info(f'[#{self.sample_count}] SCD30 CO2: {co2_val} ppm')
        else:
            self.get_logger().warning(f'Out-of-range SCD30 CO2 ignored: {co2_val}')

    def close_serial(self):
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            finally:
                self.serial_port = None

    def destroy_node(self):
        self.close_serial()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SCD30SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()