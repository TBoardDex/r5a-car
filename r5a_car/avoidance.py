"""ROS2 node: obstacle avoidance + auto-drive cruise.

Subscribes:
  /cmd_vel_raw      geometry_msgs/Twist   manual joystick command
  /scan             sensor_msgs/LaserScan 360-deg range array
  /auto_cmd         std_msgs/String JSON  {"enabled":bool,"vx":mm/s}
  /avoid_cmd        std_msgs/String JSON  {"enabled":bool}
  /config_cmd       std_msgs/String JSON  config key/values
  /c30d/telemetry   std_msgs/String JSON  chassis telemetry
Publishes:
  /cmd_vel          geometry_msgs/Twist   final motor command (after avoidance)
  /r5a/status       std_msgs/String JSON  aggregated status for web bridge
"""
import time
import json
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .protocol import load_cfg, save_cfg, CONFIG_KEYS

WATCHDOG_SEC = 0.8
CTRL_RATE = 20.0
MAX_VX = 800.0      # mm/s
MAX_WZ = 1500.0     # rad/s*1000


class Avoidance(Node):
    def __init__(self):
        super().__init__('avoidance')
        self.cfg = load_cfg()
        self.avoid_enabled = True
        self.auto_drive = False
        self.cruise_vx = self.cfg.get("cruise_vx", 300.0)
        self.manual = (0.0, 0.0, 0.0)   # mm/s, mm/s, rad/s*1000
        self.last_cmd = 0.0
        self.dodge_dir = 0
        self.dodge_start = 0.0
        self.backing_up = False
        self.back_start = 0.0
        self.avoid_active = False
        self.ranges = [float('inf')] * 360
        self.scan_stamp = 0.0
        self.tele = {"flag_stop": 1, "voltage": 0.0, "vx": 0, "vy": 0, "wz": 0,
                     "frames": 0, "updated": 0.0}

        self.create_subscription(Twist, '/cmd_vel_raw', self.on_manual, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(String, '/auto_cmd', self.on_auto, 10)
        self.create_subscription(String, '/avoid_cmd', self.on_avoid, 10)
        self.create_subscription(String, '/config_cmd', self.on_config, 10)
        self.create_subscription(String, '/c30d/telemetry', self.on_tele, 10)

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_status = self.create_publisher(String, '/r5a/status', 10)
        self.timer = self.create_timer(1.0 / CTRL_RATE, self.tick)
        self.get_logger().info('Avoidance node ready (front_angle=%.1f)' % self.cfg['front_angle'])

    # ---- callbacks ----
    def on_manual(self, msg):
        vx = max(-MAX_VX, min(MAX_VX, msg.linear.x * 1000.0))
        vy = max(-MAX_VX, min(MAX_VX, msg.linear.y * 1000.0))
        wz = max(-MAX_WZ, min(MAX_WZ, msg.angular.z * 1000.0))
        self.manual = (vx, vy, wz)
        self.last_cmd = time.time()
        self.auto_drive = False   # manual input takes over

    def on_scan(self, msg):
        if len(msg.ranges) == 360:
            self.ranges = list(msg.ranges)
            self.scan_stamp = time.time()

    def on_auto(self, msg):
        try:
            d = json.loads(msg.data)
            self.auto_drive = bool(d.get("enabled", False))
            if "vx" in d:
                self.cruise_vx = max(0.0, min(MAX_VX, float(d["vx"])))
                self.cfg["cruise_vx"] = self.cruise_vx
                save_cfg(self.cfg)
            if not self.auto_drive:
                self.dodge_dir = 0
        except (ValueError, KeyError):
            pass

    def on_avoid(self, msg):
        try:
            self.avoid_enabled = bool(json.loads(msg.data).get("enabled", True))
        except ValueError:
            pass

    def on_config(self, msg):
        try:
            d = json.loads(msg.data)
            changed = False
            for k, v in d.items():
                if k not in CONFIG_KEYS:
                    continue
                if k in ("auto_dodge",):
                    self.cfg[k] = bool(v)
                else:
                    self.cfg[k] = float(v)
                if k == "cruise_vx":
                    self.cruise_vx = float(v)
                changed = True
            if changed:
                save_cfg(self.cfg)
        except (ValueError, TypeError):
            pass

    def on_tele(self, msg):
        try:
            self.tele = json.loads(msg.data)
        except ValueError:
            pass

    # ---- helpers ----
    def body_radius(self, idx):
        """Distance from roof-center lidar to the car body outline along angle idx (mm).

        The car is a car_length x car_width rectangle centred on the lidar, with its
        nose pointing at cfg['front_angle']. Subtracting this from a raw lidar range
        gives the real bumper-to-obstacle clearance.
        """
        cfg = self.cfg
        rel = math.radians(((idx - cfg["front_angle"] + 180) % 360) - 180)
        a = cfg["car_length"] / 2.0   # 半车长 (front/back)
        b = cfg["car_width"] / 2.0    # 半车宽 (left/right)
        ca, sa = abs(math.cos(rel)), abs(math.sin(rel))
        if ca < 1e-6:
            return b
        if sa < 1e-6:
            return a
        return min(a / ca, b / sa)

    def sector_clearance(self, center, half):
        """Minimum bumper-to-obstacle clearance (mm) in a sector, body length removed."""
        best = None
        for off in range(int(-half), int(half) + 1):
            idx = int(round(center + off)) % 360
            r = self.ranges[idx] * 1000.0 - self.body_radius(idx)
            if not math.isfinite(r):
                continue
            r = max(0.0, r)
            if best is None or r < best:
                best = r
        return best

    def front_clearance(self):
        """Front bumper-to-obstacle clearance (mm) from LD14P lidar sector."""
        return self.sector_clearance(self.cfg["front_angle"], self.cfg["front_half"])

    def back_clearance(self):
        """Rear bumper-to-obstacle clearance (mm) for the 180-deg rear sector."""
        return self.sector_clearance((self.cfg["front_angle"] + 180) % 360,
                                     self.cfg["front_half"])

    def _pick_dodge_dir(self):
        """Choose a turn direction toward the more open side (1=right, -1=left)."""
        cfg = self.cfg
        fa, fh = cfg["front_angle"], cfg["front_half"]
        right = self.sector_clearance(fa + fh + 45, 45)
        left = self.sector_clearance(fa - fh - 45, 45)
        right = right if right is not None else 99999
        left = left if left is not None else 99999
        return 1 if right >= left else -1

    def _start_dodge(self, now):
        self.dodge_dir = self._pick_dodge_dir()
        self.dodge_start = now
        self.backing_up = False

    def _apply_avoid(self, vx, vy, wz):
        now = time.time()
        cfg = self.cfg
        lidar_ok = (now - self.scan_stamp) < 1.0
        if not self.avoid_enabled or vx <= 0 or not lidar_ok:
            self.dodge_dir = 0
            self.backing_up = False
            return vx, vy, wz, False

        front = self.front_clearance()
        stop, slow = cfg["stop_dist"], cfg["slow_dist"]
        clear = slow + cfg["clear_margin"]

        # 倒车阶段：先退出"贴脸"区，再转入原地转向
        if self.backing_up:
            elapsed = now - self.back_start
            rear = self.back_clearance()
            rear_blocked = (rear is not None) and (rear < cfg["back_dist"])
            if front is not None and front >= stop:
                self._start_dodge(now)                    # 已退到可转向距离
                return 0.0, vy, self.dodge_dir * cfg["avoid_wz"], True
            if rear_blocked or elapsed >= cfg["back_max_time"]:
                self._start_dodge(now)                    # 后路不通/超时，强制转向
                return 0.0, vy, self.dodge_dir * cfg["avoid_wz"], True
            return -cfg["back_speed"], vy, 0.0, True      # 继续直线倒车

        if self.dodge_dir != 0:
            elapsed = now - self.dodge_start
            still_blocked = (front is None) or (front < clear)
            if ((still_blocked or elapsed < cfg["avoid_min_turn"])
                    and elapsed < cfg["avoid_max_turn"]):
                return 0.0, vy, self.dodge_dir * cfg["avoid_wz"], True
            self.dodge_dir = 0

        if front is None:
            return vx, vy, wz, False

        if front <= stop and cfg.get("auto_dodge", True):
            if front < cfg["back_dist"]:
                self.backing_up = True                    # 贴脸：先倒车
                self.back_start = now
                return -cfg["back_speed"], vy, 0.0, True
            self._start_dodge(now)
            return 0.0, vy, self.dodge_dir * cfg["avoid_wz"], True

        if front < slow:
            scale = max(0.0, (front - stop) / (slow - stop))
            return vx * scale, vy, wz, True
        return vx, vy, wz, False

    def tick(self):
        now = time.time()
        manual_active = (now - self.last_cmd) < WATCHDOG_SEC
        if self.auto_drive:
            base = (self.cruise_vx, 0.0, 0.0)
            active = True
        elif manual_active:
            base = self.manual
            active = True
        else:
            base = (0.0, 0.0, 0.0)
            active = False

        if active:
            vx, vy, wz, avoid = self._apply_avoid(*base)
        else:
            vx, vy, wz, avoid = 0.0, 0.0, 0.0, False
            self.dodge_dir = 0
            self.backing_up = False
        self.avoid_active = avoid

        # publish final cmd_vel (SI units)
        cmd = Twist()
        cmd.linear.x = vx / 1000.0
        cmd.linear.y = vy / 1000.0
        cmd.angular.z = wz / 1000.0
        self.pub_cmd.publish(cmd)

        # publish aggregated status (same schema as old web server)
        cfg = self.cfg
        front = self.front_clearance()
        min_all = self.sector_clearance(0, 180)
        min_all_ang = self._nearest_angle(0, 180)
        lidar_ok = (now - self.scan_stamp) < 1.5
        pts_mm = [(r * 1000.0 if math.isfinite(r) else 0) for r in self.ranges]
        status = {
            "voltage": self.tele.get("voltage", 0.0),
            "flag_stop": self.tele.get("flag_stop", 1),
            "vx": self.tele.get("vx", 0),
            "vy": self.tele.get("vy", 0),
            "wz": self.tele.get("wz", 0),
            "tty_ok": (now - self.tele.get("updated", 0)) < 2.0,
            "active": active,
            "target": list(base),
            "avoid_enabled": self.avoid_enabled,
            "avoid_active": avoid,
            "dodge_dir": self.dodge_dir,
            "backing_up": self.backing_up,
            "auto_drive": self.auto_drive,
            "cruise_vx": self.cruise_vx,
            "lidar": {
                "ok": lidar_ok,
                "front": front,
                "front_angle": cfg["front_angle"],
                "min_all": min_all,
                "min_all_angle": min_all_ang,
                "speed": 0,
                "cfg": dict(cfg),
                "points": pts_mm,
            },
        }
        self.pub_status.publish(String(data=json.dumps(status)))

    def _nearest_angle(self, center, half):
        best, ang_best = None, None
        for off in range(int(-half), int(half) + 1):
            idx = int(round(center + off)) % 360
            r = self.ranges[idx] * 1000.0 - self.body_radius(idx)
            if math.isfinite(r) and (best is None or r < best):
                best, ang_best = r, idx
        return ang_best


def main(args=None):
    rclpy.init(args=args)
    node = Avoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
