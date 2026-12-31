"""ROS2 node + HTTP server on 0.0.0.0:12380 bridging the phone web remote.

HTTP API -> ROS2 topics:
  POST /api/control -> /cmd_vel_raw (Twist)
  POST /api/stop    -> /cmd_vel_raw zero + /auto_cmd disabled
  POST /api/avoid   -> /avoid_cmd (String JSON)
  POST /api/auto    -> /auto_cmd (String JSON)
  POST /api/config  -> /config_cmd (String JSON)
  GET  /api/status  <- /r5a/status (cached latest)
"""
import os
import time
import json
import signal
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String

from .web_html import HTML

PORT = 12380
MAX_VX = 800.0
MAX_WZ = 1500.0


class WebBridge(Node):
    def __init__(self):
        super().__init__('web_bridge')
        self.lock = threading.Lock()
        self.status = {}
        self.status_ts = 0.0
        self.create_subscription(String, '/r5a/status', self.on_status, 10)
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel_raw', 10)
        self.pub_auto = self.create_publisher(String, '/auto_cmd', 10)
        self.pub_avoid = self.create_publisher(String, '/avoid_cmd', 10)
        self.pub_cfg = self.create_publisher(String, '/config_cmd', 10)

    def on_status(self, msg):
        try:
            d = json.loads(msg.data)
            with self.lock:
                self.status = d
                self.status_ts = time.time()
        except ValueError:
            pass

    def get_status(self):
        with self.lock:
            d = dict(self.status)
            ts = self.status_ts
        d["web_status_age"] = round(time.time() - ts, 3) if ts else 999
        return d

    def send_cmd(self, vx, vy, wz):
        t = Twist()
        t.linear.x = vx / 1000.0
        t.linear.y = vy / 1000.0
        t.angular.z = wz / 1000.0
        self.pub_cmd.publish(t)

    def stop(self):
        self.send_cmd(0, 0, 0)
        self.pub_auto.publish(String(data=json.dumps({"enabled": False})))


class Handler(BaseHTTPRequestHandler):
    bridge = None

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, ctype, body):
        if isinstance(body, str):
            body = body.encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        if path in ('/', '/index.html'):
            self._send(200, 'text/html; charset=utf-8', HTML)
        elif path == '/api/status':
            self._send(200, 'application/json', json.dumps(self.bridge.get_status()))
        else:
            self._send(404, 'text/plain', 'not found')

    def do_POST(self):
        n = int(self.headers.get('Content-Length', 0))
        raw = self.rfile.read(n) if n else b''
        b = self.bridge
        path = self.path.split('?', 1)[0]
        if path == '/api/stop':
            b.stop()
            self._send(200, 'application/json', '{"ok":true}')
        elif path == '/api/control':
            try:
                d = json.loads(raw)
                vx = max(-MAX_VX, min(MAX_VX, float(d.get('vx', 0))))
                vy = max(-MAX_VX, min(MAX_VX, float(d.get('vy', 0))))
                wz = max(-MAX_WZ, min(MAX_WZ, float(d.get('wz', 0))))
                b.send_cmd(vx, vy, wz)
                self._send(200, 'application/json', '{"ok":true}')
            except Exception as ex:
                self._send(400, 'application/json', json.dumps({'ok': False, 'err': str(ex)}))
        elif path in ('/api/auto', '/api/avoid', '/api/config'):
            p = {'/api/auto': b.pub_auto, '/api/avoid': b.pub_avoid, '/api/config': b.pub_cfg}[path]
            try:
                p.publish(String(data=raw.decode() if raw else '{}'))
                self._send(200, 'application/json', '{"ok":true}')
            except Exception as ex:
                self._send(400, 'application/json', json.dumps({'ok': False, 'err': str(ex)}))
        else:
            self._send(404, 'text/plain', 'not found')


def main(args=None):
    rclpy.init(args=args)
    bridge = WebBridge()
    Handler.bridge = bridge

    spin_thread = threading.Thread(target=lambda: rclpy.spin(bridge), daemon=True)
    spin_thread.start()

    srv = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    signal.signal(signal.SIGINT, lambda s, f: os._exit(0))
    signal.signal(signal.SIGTERM, lambda s, f: os._exit(0))
    bridge.get_logger().info('Web bridge on 0.0.0.0:%d' % PORT)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
