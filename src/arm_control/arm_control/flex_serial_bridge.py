"""
flex_serial_bridge: real finger-pad force sensors -> /gripper/flex.

Reads the lines an Arduino running hardware/arduino/yoru_flex sends over USB
("F <left_N> <right_N>", ~100 Hz) and publishes them as
std_msgs/Float64MultiArray [left, right] on /gripper/flex: exactly what the
simulator's gripper_sim plugin publishes, so grip_controller, grip by touch,
the flex bars and plots in Yoru Arm all work unchanged.

    ros2 run arm_control flex_serial_bridge --ros-args -p port:=/dev/ttyUSB0

WSL note: USB devices need to be passed through from Windows first, e.g. with
usbipd-win (see docs/hardware.md).
"""

import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class FlexSerialBridge(Node):
    def __init__(self):
        super().__init__("flex_serial_bridge")
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud", 115200)
        import serial  # pyserial (python3-serial)

        port = self.get_parameter("port").value
        self.ser = serial.Serial(port, self.get_parameter("baud").value, timeout=0.05)
        self.ser.write(b"f")  # make sure the Arduino sends newtons, not raw values
        self.pub = self.create_publisher(Float64MultiArray, "/gripper/flex", 10)
        self.create_timer(0.005, self._read)
        self.bad = 0
        self.get_logger().info(f"reading finger force sensors from {port}")

    def _read(self):
        while self.ser.in_waiting:
            line = self.ser.readline().decode(errors="ignore").split()
            if len(line) == 3 and line[0] == "F":
                try:
                    left, right = float(line[1]), float(line[2])
                except ValueError:
                    continue
                self.pub.publish(Float64MultiArray(data=[left, right]))
            elif line:
                self.bad += 1
                if self.bad % 100 == 1:
                    self.get_logger().warn(f"unexpected line from the Arduino: {' '.join(line)!r}")


def main():
    rclpy.init()
    node = FlexSerialBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.ser.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
