"""
Filo web arayüzü (ISA-101 / SCADA tarzı) - harici bağımlılık yok.

Yalnızca Python standart kütüphanesi (http.server, json, zlib) + rclpy + mevcut
amr_msgs / std_srvs / sensor_msgs tipleri kullanılır.

  ros2 run fleet_manager fleet_web_ui --ros-args -p port:=8080
  tarayıcı: http://<rpi-ip>:8080

HTTP uçları:
  GET  /                 tek dosya HTML/CSS/JS panel (share/fleet_manager/web/index.html)
  GET  /api/state        anlık JSON durum (ajanlar, CBAA, görevler, olaylar, güvenlik)
  GET  /api/map.png      /map OccupancyGrid -> RGBA PNG (stdlib zlib)
  GET  /api/map_meta     harita çözünürlüğü / orijini / boyutu
  POST /api/submit_task  {pickup:[x,y,yaw], dropoff:[x,y,yaw], priority, description}
  POST /api/estop        {engaged: bool}                 -> /fleet/set_estop
  POST /api/reset_estop  {agent: "amr_1"}                -> /amr_X/reset_estop
  POST /api/go_charge    {agent: "amr_1"}                -> /amr_X/navigate_to_pose
                         (şarj istasyonu; yalnızca görevsiz ve kilitsiz robot)
  POST /api/override     {agents:[..], action:"HOLD", priority_agent, reason}
                                                          -> /fleet/deadlock_override

ROS girdileri: /fleet/agent_cards, /fleet/cbaa_bids, /fleet/task_announcements,
/fleet/task_status, /fleet/deadlock_events, /fleet/motor_runtime, /fleet/estop,
/amr_X/estop_state, /amr_X/virtual_obstacles, /map.
"""

from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import struct
import threading
import zlib

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from amr_msgs.msg import (AgentCard, CbaaBid, DeadlockEvent, FleetEStop, MotorRuntime,
                          TaskAnnouncement, TaskStatus)
from amr_msgs.srv import DeadlockOverride, SubmitTask
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import SetBool, Trigger

from fleet_manager.cbaa_core import local_bid
from fleet_manager.fleet_common import (ACTION_NAMES, QOS_ESTOP, QOS_LATCHED, QOS_RELIABLE,
                                        quat_from_yaw, SRV_DEADLOCK_OVERRIDE, SRV_SET_ESTOP,
                                        SRV_SUBMIT_TASK, TOPIC_AGENT_CARDS,
                                        TOPIC_BRIDGE_ESTOP_STATE, TOPIC_CBAA_BIDS,
                                        TOPIC_DEADLOCK_EVENTS, TOPIC_ESTOP,
                                        TOPIC_MOTOR_RUNTIME, TOPIC_TASK_ANNOUNCEMENTS,
                                        TOPIC_TASK_STATUS, TOPIC_VIRTUAL_OBSTACLES,
                                        yaw_from_quat)

STATE_NAMES = {0: 'IDLE', 1: 'BUSY', 2: 'CHARGING', 3: 'ERROR', 4: 'ESTOP'}
STATUS_NAMES = {0: 'SUBMITTED', 1: 'WORKING', 2: 'COMPLETED', 3: 'FAILED', 4: 'CANCELED'}
EVENT_NAMES = {0: 'TRAP', 1: 'CONFLICT', 2: 'CLEAR', 3: 'OVERRIDE', 4: 'COMMAND'}
ACTION_IDS = {name: i for i, name in ACTION_NAMES.items()}

# deneme.world ile hizalı hazır istasyonlar (x, y, yaw) - map çerçevesi
CHARGER = (0.0, 0.0, 0.0)
STATIONS = {
    'Şarj İstasyonu': CHARGER,
    'Koridor Batı': (2.0, 1.5, 0.0),
    'Koridor Doğu': (8.0, 1.5, math.pi),
    'Raf R2 Giriş': (2.2, 4.5, 0.0),
    'Raf R3 Çıkış': (7.8, -1.0, math.pi),
    'İstasyon A': (-2.0, 1.2, math.pi),
    'İstasyon B': (0.0, -2.0, 0.0),
}


def load_page():
    """Kurulu (share/fleet_manager/web) ya da kaynak ağacındaki index.html'i oku."""
    candidates = []
    try:
        candidates.append(os.path.join(get_package_share_directory('fleet_manager'), 'web',
                                       'index.html'))
    except PackageNotFoundError:
        pass
    candidates.append(os.path.join(os.path.dirname(__file__), '..', 'web', 'index.html'))
    for path in candidates:
        if os.path.isfile(path):
            with open(path, encoding='utf-8') as f:
                return f.read()
    raise FileNotFoundError('web/index.html bulunamadı: ' + ', '.join(candidates))


def png_rgba(width, height, rows):
    """Encode RGBA rows (list of bytes, top row first) as PNG using zlib only."""
    def chunk(kind, data):
        body = kind + data
        return struct.pack('>I', len(data)) + body + struct.pack('>I', zlib.crc32(body))
    raw = b''.join(b'\x00' + r for r in rows)
    return (b'\x89PNG\r\n\x1a\n'
            + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 6, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def occupancy_to_png(msg):
    """Convert an OccupancyGrid to an ISA-101 coloured RGBA PNG (occupied light grey)."""
    w, h = msg.info.width, msg.info.height
    occ, free, unk = b'\x94\xa3\xb8\xff', b'\x16\x1d\x2b\xff', b'\x0b\x0f\x17\xff'
    data = msg.data
    rows = []
    for r in range(h - 1, -1, -1):          # OccupancyGrid satır 0 = alt; PNG satır 0 = üst
        base = r * w
        rows.append(b''.join(occ if v >= 65 else (unk if v < 0 else free)
                             for v in data[base:base + w]))
    return png_rgba(w, h, rows)


class FleetWebUi(Node):

    def __init__(self):
        super().__init__('fleet_web_ui')
        p = self.declare_parameter
        self.port = int(p('port', 8080).value)
        self.host = p('host', '0.0.0.0').value
        # fleet.launch.py ile aynı biçim: virgülle ayrılmış metin ("amr_1,amr_2")
        self.robots = [r.strip().strip('/') for r in
                       str(p('robots', 'amr_1,amr_2').value).split(',') if r.strip()]
        self.w1 = float(p('w1', 0.7).value)
        self.w2 = float(p('w2', 0.3).value)
        self.alpha = float(p('alpha', 0.2).value)
        self.service_timeout = float(p('service_timeout', 5.0).value)
        self.max_cloud_points = int(p('max_cloud_points', 600).value)

        self.lock = threading.Lock()
        self.agents = {}            # id -> dict
        self.bids = {}              # id -> dict
        self.tasks = {}             # task_id -> dict
        self.events = deque(maxlen=60)
        self.runtime = {}           # id -> dict
        self.bridge_estop = {}      # id -> dict
        self.clouds = {}            # id -> [[x, y], ...]
        self.fleet_estop = {'engaged': False, 'reason': '', 'source': ''}
        self.map_png = None
        self.map_meta = None
        self.log = deque(maxlen=40)

        cg = ReentrantCallbackGroup()
        sub = self.create_subscription
        sub(AgentCard, TOPIC_AGENT_CARDS, self._on_card, QOS_RELIABLE, callback_group=cg)
        sub(CbaaBid, TOPIC_CBAA_BIDS, self._on_bid, QOS_RELIABLE, callback_group=cg)
        sub(TaskAnnouncement, TOPIC_TASK_ANNOUNCEMENTS, self._on_announce, QOS_RELIABLE,
            callback_group=cg)
        sub(TaskStatus, TOPIC_TASK_STATUS, self._on_status, QOS_RELIABLE, callback_group=cg)
        sub(DeadlockEvent, TOPIC_DEADLOCK_EVENTS, self._on_event, QOS_RELIABLE,
            callback_group=cg)
        sub(MotorRuntime, TOPIC_MOTOR_RUNTIME, self._on_runtime, QOS_RELIABLE,
            callback_group=cg)
        sub(FleetEStop, TOPIC_ESTOP, self._on_fleet_estop, QOS_ESTOP, callback_group=cg)
        sub(OccupancyGrid, '/map', self._on_map, QOS_LATCHED, callback_group=cg)
        for r in self.robots:
            sub(FleetEStop, f'/{r}/{TOPIC_BRIDGE_ESTOP_STATE}',
                lambda m, r=r: self._on_bridge_estop(r, m), QOS_LATCHED, callback_group=cg)
            sub(PointCloud2, f'/{r}/{TOPIC_VIRTUAL_OBSTACLES}',
                lambda m, r=r: self._on_cloud(r, m), 2, callback_group=cg)

        self.cli_submit = self.create_client(SubmitTask, SRV_SUBMIT_TASK, callback_group=cg)
        self.cli_estop = self.create_client(SetBool, SRV_SET_ESTOP, callback_group=cg)
        self.cli_override = self.create_client(DeadlockOverride, SRV_DEADLOCK_OVERRIDE,
                                               callback_group=cg)
        self.cli_reset = {r: self.create_client(Trigger, f'/{r}/reset_estop',
                                                callback_group=cg) for r in self.robots}
        self.nav = {r: ActionClient(self, NavigateToPose, f'/{r}/navigate_to_pose',
                                    callback_group=cg) for r in self.robots}

    # ================================================================ girdiler
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_card(self, m):
        try:
            extra = json.loads(m.card_json) if m.card_json else {}
        except ValueError:
            extra = {}
        with self.lock:
            self.agents[m.agent_id] = {
                'id': m.agent_id, 'x': m.pose.x, 'y': m.pose.y, 'theta': m.pose.theta,
                'battery': float(m.battery), 'state': STATE_NAMES.get(m.state, str(m.state)),
                'task_id': m.current_task_id, 'mode': extra.get('mode', ''),
                'goal': extra.get('goal'), 'priority': extra.get('priority', 0),
                'pose_source': (extra.get('pose') or {}).get('source', ''),
                'stamp': self._now()}

    def _on_bid(self, m):
        with self.lock:
            battery = self.agents.get(m.agent_id, {}).get('battery')
            rows = []
            for j, y, z, c, d in zip(m.task_ids, m.winning_bids, m.winning_agents,
                                     m.own_bids, m.path_lengths):
                dist_term = self.w1 * math.exp(-self.alpha * d) if d >= 0 else 0.0
                batt_term = self.w2 * battery if battery is not None and d >= 0 else 0.0
                rows.append({'task': j, 'y': y, 'z': z, 'c': c, 'd': d,
                             'dist_term': dist_term, 'batt_term': batt_term,
                             'check': local_bid(d, battery, self.w1, self.w2, self.alpha)
                             if battery is not None else None})
            self.bids[m.agent_id] = {'iteration': m.iteration, 'rows': rows,
                                     'stamp': self._now()}

    def _task(self, task_id):
        return self.tasks.setdefault(task_id, {
            'id': task_id, 'status': 'SUBMITTED', 'agent': '', 'pickup': None,
            'dropoff': None, 'priority': 0, 'description': '', 'message': '',
            'stamp': self._now()})

    def _on_announce(self, m):
        def pose3(ps):
            return [ps.pose.position.x, ps.pose.position.y, yaw_from_quat(ps.pose.orientation)]
        with self.lock:
            t = self._task(m.task_id)
            t.update(pickup=pose3(m.pickup), dropoff=pose3(m.dropoff), priority=m.priority,
                     description=m.description)

    def _on_status(self, m):
        with self.lock:
            t = self._task(m.task_id)
            t.update(status=STATUS_NAMES.get(m.status, str(m.status)),
                     agent=m.agent_id or t['agent'], message=m.message, stamp=self._now())

    def _on_event(self, m):
        with self.lock:
            self.events.appendleft({
                't': self._now(), 'agent': m.agent_id, 'other': m.other_agent_id,
                'event': EVENT_NAMES.get(m.event, str(m.event)),
                'action': ACTION_NAMES.get(m.action, ''), 'reason': m.reason,
                'x': m.pose.x, 'y': m.pose.y, 'distance': m.distance})

    def _on_runtime(self, m):
        with self.lock:
            self.runtime[m.agent_id] = {
                'active_time_s': m.active_time_s, 'uptime_s': m.uptime_s,
                'estop_count': m.estop_count, 'estop_latched': m.estop_latched,
                'estop_sources': list(m.estop_sources), 'watchdog': m.cmd_watchdog_active,
                'mcu_ok': m.mcu_ok, 'hardware_mode': m.hardware_mode,
                'cmd_vx': m.cmd_vx, 'cmd_wz': m.cmd_wz, 'stamp': self._now()}

    def _on_fleet_estop(self, m):
        with self.lock:
            self.fleet_estop = {'engaged': m.engaged, 'reason': m.reason, 'source': m.source}

    def _on_bridge_estop(self, robot, m):
        with self.lock:
            self.bridge_estop[robot] = {'engaged': m.engaged, 'reason': m.reason}

    def _on_cloud(self, robot, m):
        pts = [(float(x), float(y)) for x, y in
               point_cloud2.read_points(m, field_names=('x', 'y'), skip_nans=True)]
        step = max(1, len(pts) // self.max_cloud_points)
        with self.lock:
            self.clouds[robot] = [[round(x, 3), round(y, 3)] for x, y in pts[::step]]

    def _on_map(self, m):
        png = occupancy_to_png(m)
        with self.lock:
            self.map_png = png
            self.map_meta = {'width': m.info.width, 'height': m.info.height,
                             'resolution': m.info.resolution,
                             'origin': [m.info.origin.position.x, m.info.origin.position.y]}
        self.get_logger().info(f'Harita alındı: {m.info.width}x{m.info.height}')

    # ================================================================ çıkış
    def snapshot(self):
        now = self._now()
        with self.lock:
            agents = []
            for r in sorted(set(self.robots) | set(self.agents)):
                a = dict(self.agents.get(r, {'id': r}))
                a['age'] = now - a['stamp'] if 'stamp' in a else None
                a['runtime'] = self.runtime.get(r)
                a['bridge_estop'] = self.bridge_estop.get(r)
                agents.append(a)
            tasks = sorted(self.tasks.values(), key=lambda t: t['stamp'], reverse=True)[:30]
            return {
                'time': now, 'agents': agents, 'bids': self.bids, 'tasks': tasks,
                'events': list(self.events), 'clouds': self.clouds,
                'fleet_estop': self.fleet_estop, 'stations': STATIONS,
                'weights': {'w1': self.w1, 'w2': self.w2, 'alpha': self.alpha},
                'services': {
                    SRV_SUBMIT_TASK: self.cli_submit.service_is_ready(),
                    SRV_SET_ESTOP: self.cli_estop.service_is_ready(),
                    SRV_DEADLOCK_OVERRIDE: self.cli_override.service_is_ready(),
                    **{f'/{r}/reset_estop': c.service_is_ready()
                       for r, c in self.cli_reset.items()}},
                'map': self.map_meta, 'log': list(self.log)}

    def _note(self, text):
        with self.lock:
            self.log.appendleft({'t': self._now(), 'text': text})

    def call(self, client, request):
        """Servisi çağır (HTTP thread'inden); executor ayrı thread'de döner."""
        if not client.service_is_ready():
            return None, f'{client.srv_name} hazır değil'
        done = threading.Event()
        fut = client.call_async(request)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(self.service_timeout):
            return None, f'{client.srv_name} zaman aşımı'
        return fut.result(), ''

    def submit_task(self, body):
        req = SubmitTask.Request()
        for pose, key in ((req.pickup, 'pickup'), (req.dropoff, 'dropoff')):
            x, y, yaw = (float(v) for v in body[key])
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = x, y
            (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
             pose.pose.orientation.w) = quat_from_yaw(yaw)
        req.priority = max(0, min(255, int(body.get('priority', 0))))
        req.description = str(body.get('description', ''))[:120]
        res, err = self.call(self.cli_submit, req)
        if res is None:
            return {'ok': False, 'message': err}
        if res.accepted:
            with self.lock:
                t = self._task(res.task_id)
                t.update(pickup=list(body['pickup']), dropoff=list(body['dropoff']),
                         priority=req.priority, description=req.description)
        self._note(f'Görev gönderildi: {res.task_id or "-"} {res.message}')
        return {'ok': res.accepted, 'task_id': res.task_id, 'message': res.message}

    def set_estop(self, body):
        req = SetBool.Request()
        req.data = bool(body.get('engaged'))
        res, err = self.call(self.cli_estop, req)
        self._note(f"GLOBAL E-STOP {'AKTİF' if req.data else 'serbest'}: "
                   f"{res.message if res else err}")
        return {'ok': bool(res and res.success), 'message': res.message if res else err}

    def reset_estop(self, body):
        agent = str(body.get('agent', ''))
        cli = self.cli_reset.get(agent)
        if cli is None:
            return {'ok': False, 'message': f'bilinmeyen ajan {agent}'}
        res, err = self.call(cli, Trigger.Request())
        self._note(f'{agent} reset_estop: {res.message if res else err}')
        return {'ok': bool(res and res.success), 'message': res.message if res else err}

    def go_charge(self, body):
        """
        Send one robot to the charging station via its own Nav2 action.

        /fleet/submit_task görevi CBAA ihalesine açar ve belirli bir robota atanamaz;
        bu yüzden hedef doğrudan /amr_X/navigate_to_pose'a gönderilir. Görev yürüten
        (BUSY) ya da E-Stop'ta olan robot reddedilir: CBAA ajanının Nav2 hedefini ezmek
        görevi bozardı.
        """
        agent = str(body.get('agent', ''))
        nav = self.nav.get(agent)
        if nav is None:
            return {'ok': False, 'message': f'bilinmeyen ajan {agent}'}
        with self.lock:
            card = dict(self.agents.get(agent, {}))
        state = card.get('state')
        if state != 'IDLE':
            msg = (f'{agent} şarja gönderilemedi: durum {state or "bilinmiyor"} '
                   f'(yalnızca IDLE robot; görev bitince ya da E-Stop reset sonrası deneyin)')
            self._note(msg)
            return {'ok': False, 'message': msg}
        if not nav.server_is_ready():
            return {'ok': False, 'message': f'/{agent}/navigate_to_pose hazır değil'}
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        x, y, yaw = CHARGER
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        (goal.pose.pose.orientation.x, goal.pose.pose.orientation.y,
         goal.pose.pose.orientation.z, goal.pose.pose.orientation.w) = quat_from_yaw(yaw)
        done = threading.Event()
        fut = nav.send_goal_async(goal)
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(self.service_timeout) or fut.result() is None:
            return {'ok': False, 'message': f'/{agent}/navigate_to_pose zaman aşımı'}
        handle = fut.result()
        if not handle.accepted:
            self._note(f'{agent} şarj hedefi Nav2 tarafından reddedildi')
            return {'ok': False, 'message': 'Nav2 hedefi reddetti'}

        def on_result(f):
            status = f.result().status if f.result() is not None else -1
            text = 'ulaştı' if status == 4 else f'tamamlanamadı (durum {status})'
            self._note(f'{agent} şarj istasyonuna {text}')
        handle.get_result_async().add_done_callback(on_result)
        msg = f'{agent} şarj istasyonuna gönderildi ({x:.1f}, {y:.1f}, yaw {yaw:.1f})'
        self._note(msg)
        return {'ok': True, 'message': msg}

    def override(self, body):
        action = str(body.get('action', '')).upper()
        if action not in ACTION_IDS:
            return {'ok': False, 'message': f'geçersiz komut {action} '
                                            f'(HOLD/RELEASE/YIELD/REPLAN)'}
        req = DeadlockOverride.Request()
        req.agent_ids = [str(a) for a in body.get('agents', [])]
        req.action = ACTION_IDS[action]
        req.priority_agent = str(body.get('priority_agent', ''))
        req.reason = str(body.get('reason', 'web_ui'))[:80]
        res, err = self.call(self.cli_override, req)
        self._note(f'DeadlockOverride {action} {req.agent_ids}: {res.message if res else err}')
        return {'ok': bool(res and res.success), 'message': res.message if res else err}


def make_handler(ui):
    page = load_page().encode()
    routes_post = {'/api/submit_task': ui.submit_task, '/api/estop': ui.set_estop,
                   '/api/reset_estop': ui.reset_estop, '/api/override': ui.override,
                   '/api/go_charge': ui.go_charge}

    class Handler(BaseHTTPRequestHandler):
        server_version = 'fleet_web_ui/1.0'

        def log_message(self, *args):        # HTTP erişim logunu ROS loguna taşıma
            pass

        def _send(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj, ensure_ascii=False).encode(),
                       'application/json; charset=utf-8')

        def do_GET(self):  # noqa: N802
            path = self.path.split('?')[0]
            if path in ('/', '/index.html'):
                self._send(200, page, 'text/html; charset=utf-8')
            elif path == '/api/state':
                self._json(ui.snapshot())
            elif path == '/api/map_meta':
                self._json(ui.map_meta or {})
            elif path == '/api/map.png':
                if ui.map_png is None:
                    self._json({'error': '/map henüz alınmadı'}, 404)
                else:
                    self._send(200, ui.map_png, 'image/png')
            else:
                self._json({'error': 'bulunamadı'}, 404)

        def do_POST(self):  # noqa: N802
            fn = routes_post.get(self.path.split('?')[0])
            if fn is None:
                self._json({'error': 'bulunamadı'}, 404)
                return
            try:
                n = int(self.headers.get('Content-Length', 0))
                body = json.loads(self.rfile.read(n) or b'{}')
                self._json(fn(body))
            except (ValueError, KeyError, TypeError) as e:
                self._json({'ok': False, 'message': f'geçersiz istek: {e}'}, 400)

    return Handler


def main(args=None):
    rclpy.init(args=args)
    ui = FleetWebUi()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(ui)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    server = ThreadingHTTPServer((ui.host, ui.port), make_handler(ui))
    server.daemon_threads = True
    ui.get_logger().info(f'Filo web arayüzü: http://{ui.host}:{ui.port}')
    try:
        server.serve_forever(poll_interval=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        executor.shutdown()
        ui.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
