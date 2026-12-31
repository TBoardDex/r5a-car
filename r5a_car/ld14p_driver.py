"""ROS2 node publishing LD14P lidar as sensor_msgs/LaserScan on /scan."""
import os
import time
import math
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from .protocol import open_serial, parse_ld14p_frame, split_frames, LD14P_FRAME

TTY = "/dev/ttyLD14P"
BAUD = 115200
FRONT_HOLD = 1.2       # s: expire stale angle bins after one revolution
PUB_RATE = 20.0        # Hz
MAX_RANGE = 10.0       # m


class LD14PDriver(Node):
    def __init__(self):
        super().__init__('ld14p_driver')
        self.fd = open_serial(TTY, BAUD)
        self.lock = threading.Lock()
        self.points = [0] * 360       # mm per degree
        self.points_ts = [0.0] * 360
        self.speed = 0
        self.frames = 0
        self.bad = 0
        self.rx = b""
        self.stop_flag = False

        self.pub_scan = self.create_publisher(LaserScan, '/scan', 10)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.timer = self.create_timer(1.0 / PUB_RATE, self.publish_scan)
        self.get_logger().info('LD14P driver open on %s' % TTY)

    def read_loop(self):
        while not self.stop_flag and rclpy.ok():
            try:
                c = os.read(self.fd, 8192)
                if c:
                    self.rx += c
                    if len(self.rx) > 8192:
                        self.rx = self.rx[-4096:]
                    frames, self.rx = split_frames(self.rx, (0x54, 0x2C), None, LD14P_FRAME)
                    now = time.time()
                    with self.lock:
                        for f in frames:
                            res = parse_ld14p_frame(f)
                            if res is None:
                                self.bad += 1
                                continue
                            speed, pts = res
                            self.speed = speed
                            self.frames += 1
                            for ang, dist in pts:
                                self.points[ang] = dist
                                self.points_ts[ang] = now
                else:
                    time.sleep(0.01)
            except (BlockingIOError, OSError):
                time.sleep(0.01)
            except Exception as ex:
                self.get_logger().warn('parse error: %s' % ex)
                time.sleep(0.05)

    def publish_scan(self):
        now = time.time()
        with self.lock:
            ranges = [((self.points[i] / 1000.0) if (self.points[i] > 0 and now - self.points_ts[i] <= FRONT_HOLD)
                       else float('inf')) for i in range(360)]
            speed = self.speed
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser'
        scan.angle_min = 0.0
        scan.angle_max = 2.0 * math.pi
        scan.angle_increment = 2.0 * math.pi / 360.0
        scan.scan_time = 1.0 / max(speed / 360.0, 1.0) if speed else 0.0
        scan.time_increment = scan.scan_time / 360.0
        scan.range_min = 0.05
        scan.range_max = MAX_RANGE
        scan.ranges = ranges
        self.pub_scan.publish(scan)

    def destroy_node(self):
        self.stop_flag = True
        try:
            os.close(self.fd)
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LD14PDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
