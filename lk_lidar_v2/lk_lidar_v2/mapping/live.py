"""Display-only ROS adapter. No motion publishers."""
import json
import math
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, HTTPServer

from .coverage import Grid, mark, metrics, segment
from .replay import page


def mode_at(states, t):
    before = next((s for s in reversed(states) if s[0] <= t), None)
    after = next((s for s in states if s[0] > t), None)
    if (before and after and t-before[0] <= .25 and after[0]-t <= .25
            and before[1:] == after[1:]):
        return before[1:]
    return 'unknown', -1


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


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


def server(read):
    html = page().encode()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path not in ('/', '/snapshot'):
                self.send_error(404)
                return
            body = html if self.path=='/' else read()
            self.send_response(200)
            self.send_header('Content-Type','text/html; charset=utf-8' if self.path=='/' else 'application/json')
            self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(body)

        def log_message(self,*args):
            pass

    return HTTPServer(('127.0.0.1',8765),Handler)


def main():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import String
    from sensor_msgs.msg import Range

    rclpy.init()
    node = rclpy.create_node('lk_map_view')
    sim = node.get_parameter('use_sim_time').value
    radius = node.declare_parameter('radius',.1).value
    if not 0 < radius <= .5:
        raise ValueError('radius')
    states, pending, points = deque(maxlen=500), deque(maxlen=50), deque(maxlen=20000)
    current = None
    reset = False
    sonar = None
    last = 0.
    body = b'null'

    def status(msg):
        try:
            s = json.loads(msg.data)
            t = int(s['t_ns'])/1e9
            mode = s['mode'] if s['source']=='live' and s['dry_run'] is False else 'unknown'
            if states and t <= states[-1][0]:
                states.clear()
            states.append((t,mode,int(s['epoch'])))
        except (ValueError,KeyError,TypeError,OverflowError):
            states.clear()

    def grid(msg):
        nonlocal current
        i = msg.info
        if (msg.header.frame_id=='lk_map' and 0<i.width*i.height==len(msg.data)
                and i.width*i.height<=4000000 and .005<=i.resolution<=1):
            current = msg

    def pose(msg):
        if msg.header.frame_id!='lk_map':
            return
        p, stamp = msg.pose.pose, msg.header.stamp
        q = stamp.sec+stamp.nanosec*1e-9,p.position.x,p.position.y,yaw(p.orientation)
        if all(map(math.isfinite,q)):
            pending.append(q)

    def distance(msg):
        nonlocal sonar
        sonar = None
        if msg.radiation_type==Range.ULTRASOUND and 0<msg.min_range<=msg.range<=msg.max_range and math.isfinite(msg.range):
            sonar = time.monotonic(),msg.range

    def refresh():
        nonlocal body,reset,last
        now = node.get_clock().now().nanoseconds/1e9
        while pending and pending[0][0] <= now-.25:
            q = pending.popleft()
            if points:
                prev = points[-1]
                dt = q[0]-prev[0]
                if dt<=0 or math.dist(q[1:3],prev[1:3])>.25*dt+.1 or len(points)==points.maxlen:
                    points.clear()
                    reset = True
            points.append((*q,*mode_at(states,q[0])))
        if current is None or now-last < 1:
            return
        last = now
        i = current.info
        g = Grid(i.width,i.height,i.resolution,i.origin.position.x,i.origin.position.y,yaw(i.origin.orientation))
        cells = [1 if v==100 else 2 if v==0 else 0 for v in current.data]
        warn = '定位中断或静止，保留最后车姿' if not points or now-points[-1][0]>2 else ''
        if reset:
            warn += ' 定位或历史已重置，仅统计新段'
        if sonar and time.monotonic()-sonar[0]<.5:
            warn += f' 前方超声 {sonar[1]:.2f} m'
        result = snapshot(g,cells,points,radius,warn,reset)
        result.update(kind='录包回放' if sim else '实时地图',note='只读 · 请核对足迹半径 · 数据时间 %.1f s'%now)
        body = json.dumps(result,allow_nan=False).encode()

    node.create_subscription(String,'/patrol/status',status,20)
    node.create_subscription(OccupancyGrid,'/lk_map/grid',grid,
                             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(PoseWithCovarianceStamped,'/lk_map/pose',pose,10)
    topic = node.declare_parameter('sonar_topic','').value
    if topic:
        from rclpy.qos import qos_profile_sensor_data
        node.create_subscription(Range,topic,distance,qos_profile_sensor_data)
    node.create_timer(.1,refresh)
    http = server(lambda: body)
    threading.Thread(target=http.serve_forever,daemon=True).start()
    try:
        rclpy.spin(node)
    finally:
        http.shutdown()
        http.server_close()
        node.destroy_node()
        rclpy.try_shutdown()
