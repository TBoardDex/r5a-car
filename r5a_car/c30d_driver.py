"""ROS2 node driving the WHEELTEC C30D chassis over /dev/ttyACM0.

Subscribes:
  /cmd_vel        geometry_msgs/Twist   linear.x (m/s), angular.z (rad/s)
Publishes:
  /c30d/telemetry std_msgs/String (JSON) voltage, flag_stop, vx, vy, wz
  /odom           nav_msgs/Odometry     dead-reckoned pose from /cmd_vel
"""
import os
import time
import json
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion

from .protocol import (open_serial, c30d_frame, parse_c30d_telemetry,
                       split_frames, CFG_FILE)

TTY = "/dev/ttyC30D"
BAUD = 115200
WATCHDOG_SEC = 0.8
TX_INTERVAL = 0.05
MAX_VX = 800       # mm/s
MAX_WZ = 1500      # rad/s * 1000
WHEEL_SPACING = 0.32   # m (approx, for dead-reckoning only)


class C30DDriver(Node):
    def __init__(self):
        super().__init__('c30d_driver')
        self.fd = open_serial(TTY, BAUD)
        self.lock = threading.Lock()
        self.target = (0.0, 0.0, 0.0)   # mm/s, mm/s, rad/s*1000
        self.last_cmd = 0.0
        self.telemetry = {"flag_stop": 1, "voltage": 0.0, "vx": 0, "vy": 0, "wz": 0,
                          "frames": 0, "updated": 0.0}
        self.rx = b""
        self.stop_flag = False

        # dead reckoning state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_odom_t = time.time()

        self.sub_cmd = self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.pub_tele = self.create_publisher(String, '/c30d/telemetry', 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.get_logger().info('C30D driver open on %s' % TTY)

    def on_cmd(self, msg):
        vx = max(-MAX_VX, min(MAX_VX, msg.linear.x * 1000.0))
        vy = max(-MAX_VX, min(MAX_VX, msg.linear.y * 1000.0))
        wz = max(-MAX_WZ, min(MAX_WZ, msg.angular.z * 1000.0))
        with self.lock:
            self.target = (vx, vy, wz)
            self.last_cmd = time.time()

    def send(self, vx, vy, wz):
        try:
            os.write(self.fd, c30d_frame(int(vx), int(vy), int(wz)))
        except OSError:
            pass

    def loop(self):
        while not self.stop_flag and rclpy.ok():
            with self.lock:
                active = (time.time() - self.last_cmd) < WATCHDOG_SEC
                vx, vy, wz = self.target if active else (0, 0, 0)
            self.send(vx, vy, wz)

            # integrate odometry (approximate)
            now = time.time()
            dt = min(0.2, now - self.last_odom_t)
            self.last_odom_t = now
            v = vx / 1000.0
            w = wz / 1000.0
            self.x += v * __import__('math').cos(self.yaw) * dt
            self.y += v * __import__('math').sin(self.yaw) * dt
            self.yaw += w * dt
            self._publish_odom(now, v, w)

            try:
                c = os.read(self.fd, 4096)
                if c:
                    self.rx += c
                    frames, self.rx = split_frames(self.rx, (0x7B,), 22, 24)
                    if frames:
                        f = frames[-1]
                        x = 0
                        for k in range(22):
                            x ^= f[k]
                        if x == f[22]:
                            t = parse_c30d_telemetry(f)
                            t["frames"] = self.telemetry["frames"] + len(frames)
                            t["updated"] = now
                            self.telemetry = t
                            self.pub_tele.publish(String(data=json.dumps(t)))
            except (BlockingIOError, OSError):
                pass
            time.sleep(TX_INTERVAL)

    def _publish_odom(self, now, v, w):
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_link'
        o.pose.pose.position.x = self.x
        o.pose.pose.position.y = self.y
        o.twist.twist.linear.x = v
        o.twist.twist.angular.z = w
        o.pose.pose.orientation = Quaternion(
            x=0.0, y=0.0,
            z=__import__('math').sin(self.yaw / 2.0),
            w=__import__('math').cos(self.yaw / 2.0))
        self.pub_odom.publish(o)

    def destroy_node(self):
        self.stop_flag = True
        self.send(0, 0, 0)
        try:
            os.close(self.fd)
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = C30DDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
