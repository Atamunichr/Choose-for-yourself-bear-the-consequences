"""Display-only ROS adapter and live HTTP view. No motion publishers."""
import json
import math
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .coverage import Grid, mark, metrics, segment
from .replay import page

MODES = ('idle', 'manual', 'auto', 'fault', 'estop')


def mode_at(states, t):
    before = next((s for s in reversed(states) if s[0] <= t), None)
    after = next((s for s in states if s[0] > t), None)
    if (before and after and t-before[0] <= .25 and after[0]-t <= .25
            and before[1:] == after[1:]):
        return before[1:]
    return 'unknown', -1


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def _is_false(value):
    """Accept JSON booleans and the string spellings used by older CSV exports."""
    if value is None:
        return True
    if isinstance(value, str):
        return value.strip().lower() in ('false', '0', '')
    return value is False or value == 0


def normalize_status(s):
    """Parse the team /patrol/status JSON contract into (time_s, mode, epoch).

    The team contract uses t_ns, mode=IDLE/MANUAL/AUTO/ESTOP/FAULT, epoch and
    dry_run, without a source field. Messages from the live topic are therefore
    assumed to be 'live'. dry_run=true is a static-debug message: keep showing
    the map, but do not count its AUTO state as autonomous footprint.
    """
    if not isinstance(s, dict):
        raise ValueError('status')
    t_ns, epoch = s['t_ns'], s['epoch']
    if type(t_ns) is not int or t_ns <= 0:
        raise ValueError('t_ns')
    if type(epoch) is not int or epoch < 0:
        raise ValueError('epoch')
    raw_mode = s.get('mode', s.get('state'))
    if not isinstance(raw_mode, str) or raw_mode.lower() not in MODES:
        raise ValueError('mode')
    mode = raw_mode.lower()
    if s.get('source', 'live') != 'live' or not _is_false(s.get('dry_run', False)):
        mode = 'unknown'
    return t_ns / 1e9, mode, epoch


def snapshot(grid, cells, points, radius, warning, reset):
    free = {i for i,v in enumerate(cells) if v==2}
    visited, path, prev = set(), [], None
    for p in points:
        mark(grid,visited,prev,p,radius)
        path.append(segment(grid,prev,p))
        prev = p
    stats = metrics(free,visited,grid.r)
    if reset:
        stats['percent'] = None
    return dict(grid=dict(vars(grid),radius=radius),frame=dict(
        cells=cells,path=path,green=sorted(free & visited),warning=warning,**stats))


class LiveMap:
    """ROS-free live map state, shared by the node callbacks and unit tests."""

    def __init__(self, radius=.1, sim=False):
        if not 0 < radius <= .5:
            raise ValueError('radius')
        self.radius = radius
        self.kind = '录包回放' if sim else '实时地图'
        self.states = deque(maxlen=500)
        self.pending = deque(maxlen=50)
        self.points = deque(maxlen=20000)
        self.current = None
        self.reset = False
        self.segment = 0
        self.sonar = None
        self.last = None
        self.body = b'null'

    def read_status(self, text):
        try:
            row = normalize_status(json.loads(text))
        except (ValueError, KeyError, TypeError, OverflowError):
            self.states.clear()
            return False
        t = row[0]
        if self.states and t < self.states[-1][0]:
            self.states.clear()
        elif self.states and t == self.states[-1][0]:
            self.states.pop()
        self.states.append(row)
        return True

    def receive_grid(self, msg):
        try:
            i = msg.info
            ok = (msg.header.frame_id == 'lk_map' and 0 < i.width*i.height == len(msg.data)
                  and i.width*i.height <= 4000000 and .005 <= i.resolution <= 1)
        except (AttributeError, TypeError):
            ok = False
        if ok:
            self.current = msg
        return ok

    def receive_pose(self, msg):
        try:
            if msg.header.frame_id != 'lk_map':
                return False
            p, stamp = msg.pose.pose, msg.header.stamp
            row = (stamp.sec+stamp.nanosec*1e-9, p.position.x, p.position.y, yaw(p.orientation))
        except (AttributeError, TypeError):
            return False
        if not all(map(math.isfinite, row)):
            return False
        self.pending.append(row)
        return True

    def refresh(self, now):
        """Drain delayed poses and rebuild /snapshot at most once a second."""
        while self.pending and self.pending[0][0] <= now-.25:
            q = self.pending.popleft()
            if self.points:
                prev = self.points[-1]
                dt = q[0]-prev[0]
                if (dt <= 0 or math.dist(q[1:3], prev[1:3]) > .25*dt+.1
                        or len(self.points) == self.points.maxlen):
                    self.points.clear()
                    self.reset = True
                    self.segment += 1
            self.points.append((*q, *mode_at(self.states, q[0])))
        if self.current is None or (self.last is not None and now-self.last < 1):
            return False
        self.last = now
        i = self.current.info
        g = Grid(i.width, i.height, i.resolution, i.origin.position.x, i.origin.position.y,
                 yaw(i.origin.orientation))
        cells = [1 if v == 100 else 2 if v == 0 else 0 for v in self.current.data]
        warn = '定位中断或静止，保留最后车姿' if not self.points or now-self.points[-1][0] > 2 else ''
        if self.reset:
            warn += ' 定位或历史已重置，仅统计新段'
        if self.sonar and time.monotonic()-self.sonar[0] < .5:
            warn += f' 前方超声 {self.sonar[1]:.2f} m'
        result = snapshot(g, cells, self.points, self.radius, warn, self.reset)
        result.update(segment=self.segment, kind=self.kind, note='只读 · 请核对足迹半径 · 数据时间 %.1f s' % now,
                      wall_time=time.time())
        self.body = json.dumps(result, allow_nan=False).encode()
        return True


def server(read, host='127.0.0.1', port=8765, archive=None):
    html = page()
    if archive:
        from pathlib import Path
        base = Path(__file__).parent
        html = html.replace('<!--ARCHIVES-->', (base/'library.html').read_text('utf8'))
        html = html.replace('/*LIBRARY*/null', "'offline'" if archive.offline else "'live'")
    html = html.encode()

    class Handler(BaseHTTPRequestHandler):
        def local(self):
            return self.headers.get('Host') in ('127.0.0.1:%d' % self.server.server_port,
                                                'localhost:%d' % self.server.server_port)

        def archive_api(self, post):
            if not archive or not self.local():
                return self.send_error(403)
            try:
                data = None
                if post:
                    size = int(self.headers.get('Content-Length', '0'))
                    if not 0 < size <= 4096:
                        raise ValueError('请求长度异常')
                    # Drain the bounded body before returning 403 so Windows can deliver the reply.
                    raw = self.rfile.read(size)
                    if (self.headers.get('Origin') != 'http://'+self.headers['Host']
                            or self.headers.get('X-Patrol') != 'archive'):
                        return self.send_error(403)
                    data = json.loads(raw)
                    if not isinstance(data, dict):
                        raise ValueError('请求格式无效')
                body = json.dumps(archive.api(self.path, data), ensure_ascii=False).encode()
                code = 200
            except Exception as exc:
                body = json.dumps(dict(error=str(exc))).encode()
                code = 409
            self.send_response(code)
            self.send_header('Cache-Control','no-store')
            self.send_header('Content-Type','application/json; charset=utf-8')
            self.send_header('Content-Length',str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            self.archive_api(True)

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            if archive and not self.local():
                return self.send_error(403)
            if archive and path in ('/versions', '/version'):
                return self.archive_api(False)
            if path not in ('/', '/snapshot'):
                self.send_error(404)
                return
            try:
                body = html if path == '/' else read()
            except TimeoutError:
                self.send_error(503, 'Map updates paused')
                return
            self.send_response(200)
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('Content-Type', 'text/html; charset=utf-8' if path == '/' else 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *args):
            pass

    return ThreadingHTTPServer((host, port), Handler)


def attach(node):
    """Use the same subscriptions and map timing for HTTP and SSH sessions."""
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import String
    from sensor_msgs.msg import Range

    sim = bool(node.get_parameter('use_sim_time').value)
    radius = float(node.declare_parameter('radius', .1).value)
    view = LiveMap(radius, sim=sim)

    def status(msg):
        view.read_status(msg.data)

    def distance(msg):
        view.sonar = None
        if (msg.radiation_type == Range.ULTRASOUND and 0 < msg.min_range <= msg.range <= msg.max_range
                and math.isfinite(msg.range)):
            view.sonar = time.monotonic(), msg.range

    node.create_subscription(String, '/patrol/status', status, 20)
    node.create_subscription(OccupancyGrid, '/lk_map/grid', view.receive_grid,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PoseWithCovarianceStamped, '/lk_map/pose', view.receive_pose, 10)
    topic = node.declare_parameter('sonar_topic', '').value
    if topic:
        from rclpy.qos import qos_profile_sensor_data
        node.create_subscription(Range, topic, distance, qos_profile_sensor_data)
    node.create_timer(.1, lambda: view.refresh(node.get_clock().now().nanoseconds / 1e9))
    return view


def main():
    import rclpy

    rclpy.init()
    node = rclpy.create_node('lk_map_view')
    view = attach(node)
    host = str(node.declare_parameter('web_host', '127.0.0.1').value)
    port = int(node.declare_parameter('web_port', 8765).value)
    if not 1 <= port <= 65535:
        raise ValueError('web_port')
    http = server(lambda: view.body, host=host, port=port)
    threading.Thread(target=http.serve_forever, daemon=True, name='lk_map_view_http').start()
    node.get_logger().info('实时地图: http://%s:%d/' % (host, http.server_address[1]))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        http.shutdown()
        http.server_close()
        node.destroy_node()
        rclpy.try_shutdown()
