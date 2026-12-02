"""
DRPA canlı testi: kafa kafaya kilitlenme + manuel DeadlockOverride.

launch_sim.launch.py ve fleet.launch.py çalışırken:
  ros2 run fleet_manager drpa_e2e_test [--ros-args -p db_path:=...]

Dünya (deneme.world): shelf_r3 (y = 0) ile shelf_r2 (y = 3) arası, x in [3, 7]
2.8 m genişlikli koridor. Robotlar bu koridorda karşılıklı geçer.
1. Kurulum (setup parametresi): amr_1 -> (3.2, 1.5, 0), amr_2 -> (6.8, 1.5, pi)
   Robotlar koridorun İÇİNDE, birbirine bakarak başlar: raf etrafından dolaşmak
   karşı robotun yanından geçmekten çok uzun olduğundan çatışma kaçınılmazdır.
2. Eşzamanlı görevler (t1/t2 parametreleri), ikisi de koridorun karşı ucuna:
     T1: (3.6, 1.5) -> (8.5, 1.5)   [amr_1'e yakın]
     T2: (6.4, 1.5) -> (1.5, 1.5)   [amr_2'ye yakın]
   Kontroller: CONFLICT/TRAP olayı, kaybedenin YIELD + RELEASE komutları,
   /amr_X/virtual_obstacles'ın amr_1 local/global costmap'ini işaretlemesi
   (lidar diğer robotun gövdesini göremez: şasi üstü 0.42 m < lidar 0.50 m),
   footprint çokgenlerinin hiç kesişmemesi, iki görevin de COMPLETED olması.
3. Üçüncü görev sürerken /fleet/deadlock_override HOLD -> RELEASE: robot durur,
   görev korunur, sonra tamamlanır; olaylar SQLite deadlock_events'te.
"""

import json
import math
import os
import re
import subprocess
import sys
import threading
import time

from amr_msgs.msg import AgentCard, DeadlockEvent, TaskStatus
from amr_msgs.srv import DeadlockOverride, SubmitTask
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

from fleet_manager.drpa_core import (body_center, convex_polygons_intersect,
                                     footprint_polygon, point_in_polygon)
from fleet_manager.fleet_common import (QOS_RELIABLE, quat_from_yaw, SRV_DEADLOCK_OVERRIDE,
                                        SRV_SUBMIT_TASK, TOPIC_AGENT_CARDS,
                                        TOPIC_DEADLOCK_EVENTS, TOPIC_TASK_STATUS,
                                        yaw_from_quat)
from fleet_manager.fleet_db import FleetDatabase

REQ = DeadlockOverride.Request
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy)
                                               / (dx * dx + dy * dy)))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def penetration(a, b):
    """Return the SAT penetration depth of two intersecting convex polygons [m]."""
    depth = math.inf
    for poly in (a, b):
        for i in range(len(poly)):
            x0, y0 = poly[i]
            x1, y1 = poly[(i + 1) % len(poly)]
            ax, ay = y0 - y1, x1 - x0
            n = math.hypot(ax, ay)
            ax, ay = ax / n, ay / n
            pa = [ax * px + ay * py for px, py in a]
            pb = [ax * px + ay * py for px, py in b]
            depth = min(depth, min(max(pa), max(pb)) - max(min(pa), min(pb)))
    return depth


def polygon_gap(a, b):
    """Return the min distance between convex polygons; negative = penetration depth."""
    if convex_polygons_intersect(a, b):
        return -penetration(a, b)
    d = math.inf
    for p, q in ((a, b), (b, a)):
        for v in p:
            for i in range(len(q)):
                d = min(d, _seg_dist(v, q[i], q[(i + 1) % len(q)]))
    return d


class GazeboTruth:
    """
    Read ground-truth model poses from `gz topic -e /gazebo/default/pose/info`.

    AMCL/odometri hatasından bağımsız çarpışma kontrolü için. gz bulunamazsa
    available False kalır ve test TF pozlarına döner.
    """

    def __init__(self, models):
        self.models = set(models)
        self.poses = {}
        self.lock = threading.Lock()
        try:
            self.proc = subprocess.Popen(['gz', 'topic', '-e', '/gazebo/default/pose/info'],
                                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                         text=True)
        except OSError:
            self.proc = None
            return
        threading.Thread(target=self._read, daemon=True).start()

    @property
    def available(self):
        with self.lock:
            return self.models <= set(self.poses)

    def _read(self):
        name, pos, ori, block = None, {}, {}, None
        for line in self.proc.stdout:
            line = line.strip()
            m = re.match(r'name: "([^"]+)"', line)
            if m:
                name, pos, ori = m.group(1), {}, {}
                continue
            if line.startswith('position'):
                block = pos
            elif line.startswith('orientation'):
                block = ori
            m = re.match(r'([xyzw]): (\S+)', line)
            if m and block is not None:
                block[m.group(1)] = float(m.group(2))
                if block is ori and len(ori) == 4 and name in self.models and len(pos) >= 2:
                    yaw = math.atan2(2 * (ori['w'] * ori['z'] + ori['x'] * ori['y']),
                                     1 - 2 * (ori['y'] ** 2 + ori['z'] ** 2))
                    with self.lock:
                        self.poses[name] = (pos['x'], pos['y'], yaw)
                    block = None

    def pose(self, name):
        with self.lock:
            return self.poses.get(name)

    def close(self):
        if self.proc is not None:
            self.proc.terminate()


class Grid:
    """OccupancyGrid + OccupancyGridUpdate yamalarıyla güncel tutulan costmap."""

    def __init__(self):
        self.msg = None
        self.data = None

    def on_full(self, msg):
        self.msg = msg
        self.data = list(msg.data)

    def on_update(self, u):
        if self.msg is None:
            return
        w = self.msg.info.width
        for row in range(u.height):
            base = (u.y + row) * w + u.x
            self.data[base:base + u.width] = u.data[row * u.width:(row + 1) * u.width]

    def cost(self, x, y, tf_buffer=None):
        """Return the cost at map-frame (x, y); converts to the grid frame if needed."""
        if self.msg is None:
            return None
        frame = self.msg.header.frame_id
        if frame != 'map':
            try:
                t = tf_buffer.lookup_transform(frame, 'map', Time()).transform
            except TransformException:
                return None
            yaw = yaw_from_quat(t.rotation)
            x, y = (t.translation.x + math.cos(yaw) * x - math.sin(yaw) * y,
                    t.translation.y + math.sin(yaw) * x + math.cos(yaw) * y)
        info = self.msg.info
        cx = int((x - info.origin.position.x) / info.resolution)
        cy = int((y - info.origin.position.y) / info.resolution)
        if not (0 <= cx < info.width and 0 <= cy < info.height):
            return None
        return self.data[cy * info.width + cx]


class DrpaE2ETest(Node):

    def __init__(self):
        super().__init__('drpa_e2e_test', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.db_path = self.declare_parameter('db_path', '~/.ros/amr_fleet.db').value
        self.timeout = float(self.declare_parameter('timeout', 300.0).value)
        self.robots = ['amr_1', 'amr_2']
        p = self.declare_parameter
        # [amr_2 x, y, yaw, amr_1 x, y, yaw] ; görev: [px, py, pyaw, dx, dy, dyaw]
        self.setup = list(p('setup', [6.8, 1.5, math.pi, 3.2, 1.5, 0.0]).value)
        self.t1 = list(p('t1', [3.6, 1.5, 0.0, 8.5, 1.5, 0.0]).value)
        self.t2 = list(p('t2', [6.4, 1.5, math.pi, 1.5, 1.5, math.pi]).value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cards, self.statuses, self.events = {}, [], []
        self.cloud_pts = {r: 0 for r in self.robots}
        self.grids = {'local': Grid(), 'global': Grid()}
        self.min_gap, self.collision = math.inf, False
        self.truth = GazeboTruth(self.robots)
        self.max_loc_error = {r: 0.0 for r in self.robots}
        self.ring_checks = {'local': [], 'global': []}
        self.track2 = []                       # amr_2 gövde merkezi geçmişi (t, x, y)
        self.ghost = {'local': [], 'global': []}
        self.ghost_worst = {'local': (0.0,), 'global': (0.0,)}
        self.last_ghost_check = 0.0
        self.results = []
        self.create_subscription(AgentCard, TOPIC_AGENT_CARDS, self._on_card, QOS_RELIABLE)
        self.create_subscription(TaskStatus, TOPIC_TASK_STATUS,
                                 lambda m: self.statuses.append(
                                     (m.task_id, m.agent_id, m.status)), QOS_RELIABLE)
        self.create_subscription(DeadlockEvent, TOPIC_DEADLOCK_EVENTS,
                                 self.events.append, QOS_RELIABLE)
        for r in self.robots:
            self.create_subscription(PointCloud2, f'/{r}/virtual_obstacles',
                                     lambda m, r=r: self._on_cloud(r, m), 10)
        g = self.grids
        self.static = Grid()     # /map: statik engellerin inscribed hücreleri iz sayılmasın
        self.static_mask = None
        self.create_subscription(OccupancyGrid, '/map', self.static.on_full, LATCHED)
        self.create_subscription(OccupancyGrid, '/amr_1/local_costmap/costmap',
                                 g['local'].on_full, 10)
        self.create_subscription(OccupancyGrid, '/amr_1/global_costmap/costmap',
                                 g['global'].on_full, LATCHED)
        self.create_subscription(OccupancyGridUpdate, '/amr_1/global_costmap/costmap_updates',
                                 g['global'].on_update, 10)
        self.nav = {r: ActionClient(self, NavigateToPose, f'/{r}/navigate_to_pose')
                    for r in self.robots}
        self.submit = self.create_client(SubmitTask, SRV_SUBMIT_TASK)
        self.override = self.create_client(DeadlockOverride, SRV_DEADLOCK_OVERRIDE)
        self.create_timer(0.1, self._monitor)

    # --------------------------------------------------------------- girdiler
    def _on_card(self, msg):
        try:
            extra = json.loads(msg.card_json)
        except ValueError:
            extra = {}
        self.cards[msg.agent_id] = (msg, extra)

    def _on_cloud(self, robot, msg):
        self.cloud_pts[robot] = max(self.cloud_pts[robot], msg.width * msg.height)

    def _pose(self, r):
        try:
            t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
            tr = t.transform
            return tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation)
        except TransformException:
            return None

    def _monitor(self):
        p1, p2 = self._pose('amr_1'), self._pose('amr_2')
        if p1 is None or p2 is None:
            return
        # Çarpışma: Gazebo gerçek pozları (yoksa TF/AMCL)
        g1, g2 = (self.truth.pose('amr_1'), self.truth.pose('amr_2')) \
            if self.truth.available else (p1, p2)
        for r, est, gt in (('amr_1', p1, g1), ('amr_2', p2, g2)):
            self.max_loc_error[r] = max(self.max_loc_error[r],
                                        math.hypot(est[0] - gt[0], est[1] - gt[1]))
        gap = polygon_gap(footprint_polygon(*g1), footprint_polygon(*g2))
        self.min_gap = min(self.min_gap, gap)
        if gap <= 0.0:
            self.collision = True
        # amr_2 gövde merkezi etrafında r = 0.4 m çember (sanal disk halkası); amr_1'in
        # kendi footprint'i içine düşen noktalar hariç. Lidar bu hücreleri göremez.
        c1 = body_center(*p1)
        c2 = body_center(*p2)
        d12 = math.hypot(c1[0] - c2[0], c1[1] - c2[1])
        if 1.3 < d12 < 2.8:
            own = footprint_polygon(*p1, margin=0.2)
            pts = [(c2[0] + 0.4 * math.cos(k * math.pi / 16),
                    c2[1] + 0.4 * math.sin(k * math.pi / 16)) for k in range(32)]
            pts = [p for p in pts if not point_in_polygon(p[0], p[1], own)]
            for name, grid in self.grids.items():
                costs = [grid.cost(p[0], p[1], self.tf_buffer) for p in pts]
                costs = [c for c in costs if c is not None]
                if costs:
                    marked = sum(1 for c in costs if c >= 99) / len(costs)
                    self.ring_checks[name].append(marked)
        self._ghost_check(p1, c2)

    def _trap_blobs(self):
        """amr_1'in kendi I_trap sanal engel merkezleri (meşru, hayalet değil)."""
        out = []
        for e in self.events:
            if e.event == DeadlockEvent.TRAP and e.agent_id == 'amr_1':
                m = re.search(r'\(([-0-9.]+), ([-0-9.]+)\) önüne', e.reason)
                if m:
                    out.append((float(m.group(1)), float(m.group(2))))
        return out

    def _final_ghost_cells(self, min_lethal=5):
        """
        Find connected lethal-cell clusters outside the static map and amr_2's disk.

        Nav2'nin kendi global costmap'i (/amr_1/global_costmap/get_costmap, ham
        değerler: 253 inscribed, 254 lethal) kullanılır. Statik harita ve güncel amr_2
        diski dışındaki lethal (254) hücreler 8-komşulukla bağlı bileşenlere ayrılır.
        Bir DRPA disk kalıntısı çok sayıda lethal hücreden oluşur; tekil lidar noktası
        (ör. diğer robotun LiDAR başlığı) 1 lethal hücre + inscribed halkadır.
        Döndürür: (hayalet kümeler [>= min_lethal], izole kümeler [< min_lethal]);
        her küme (lethal hücre sayısı, merkez x, merkez y). Hata: (None, None).
        """
        cli = self.create_client(GetCostmap, '/amr_1/global_costmap/get_costmap')
        p2 = self._pose('amr_2')
        if not cli.wait_for_service(timeout_sec=5.0) or p2 is None:
            return None, None
        res = self._wait_future(cli.call_async(GetCostmap.Request()))
        if res is None:
            return None, None
        c2 = body_center(*p2)
        md = res.map.metadata
        w, r0 = md.size_x, md.resolution
        ox, oy = md.origin.position.x, md.origin.position.y
        cells = set()
        for i, v in enumerate(res.map.data):
            if v != 254:
                continue
            x = ox + (i % w + 0.5) * r0
            y = oy + (i // w + 0.5) * r0
            if math.hypot(x - c2[0], y - c2[1]) < 1.3 or self._near_static(x, y):
                continue
            cells.add((i % w, i // w))
        ghosts, isolated = [], []
        while cells:
            stack = [cells.pop()]
            comp = []
            while stack:
                cx, cy = stack.pop()
                comp.append((cx, cy))
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nb = (cx + dx, cy + dy)
                        if nb in cells:
                            cells.remove(nb)
                            stack.append(nb)
            mx = ox + (sum(c[0] for c in comp) / len(comp) + 0.5) * r0
            my = oy + (sum(c[1] for c in comp) / len(comp) + 0.5) * r0
            entry = (len(comp), round(mx, 2), round(my, 2))
            (ghosts if len(comp) >= min_lethal else isolated).append(entry)
        return ghosts, isolated

    def _near_static(self, x, y, r=0.5):
        """
        Check whether a static obstacle lies within r of (x, y).

        r, AMCL konum hatasını (~0.2-0.3 m) kapsar: lidarın işaretlediği gerçek raf
        hücreleri statik haritaya göre bu kadar kayabilir ve hayalet sayılmamalıdır.
        /map bir kez r kadar genişletilir (kutu filtresi, hücre çözünürlüğünde):
        seyrek örnekleme 0.2 m'lik ince duvarları kaçırır.
        """
        m = self.static.msg
        if m is None:
            return True
        if self.static_mask is None:
            info = m.info
            occ = (np.array(m.data, dtype=np.int16).reshape(info.height, info.width) >= 65)
            k = int(math.ceil(r / info.resolution))
            pad = np.pad(occ.astype(np.int32), k)
            ii = pad.cumsum(0).cumsum(1)
            ii = np.pad(ii, ((1, 0), (1, 0)))
            n = 2 * k + 1
            box = ii[n:, n:] - ii[:-n, n:] - ii[n:, :-n] + ii[:-n, :-n]
            self.static_mask = box > 0
        info = m.info
        cx = int((x - info.origin.position.x) / info.resolution)
        cy = int((y - info.origin.position.y) / info.resolution)
        if not (0 <= cx < info.width and 0 <= cy < info.height):
            return True
        return bool(self.static_mask[cy, cx])

    def _ghost_check(self, p1, c2):
        """
        Measure ghost trails left behind amr_2 in amr_1's costmaps.

        amr_2'nin >= 4 s önceki ve şimdiki konumundan >= 2.5 m uzak eski konumları
        hâlâ işaretli mi? (2.5 m = halka 0.4 + disk 0.75 + inscribed 0.12 + global
        costmap 1 Hz gecikmesi ~0.5 + pay; daha yakını güncel diskle karışır.)
        """
        t = self.get_clock().now().nanoseconds * 1e-9
        self.track2.append((t, c2[0], c2[1]))
        if t - self.last_ghost_check < 1.0:
            return
        self.last_ghost_check = t
        own = footprint_polygon(*p1, margin=0.2)
        blobs = self._trap_blobs()
        for ts, x, y in self.track2[::5]:
            if t - ts < 4.0 or math.hypot(x - c2[0], y - c2[1]) < 2.5:
                continue
            if any(math.hypot(x - bx, y - by) < 1.0 for bx, by in blobs):
                continue
            pts = [(x + 0.4 * math.cos(k * math.pi / 8), y + 0.4 * math.sin(k * math.pi / 8))
                   for k in range(16)]
            pts = [q for q in pts if not point_in_polygon(q[0], q[1], own)
                   and not self._near_static(q[0], q[1])]
            for name, grid in self.grids.items():
                costs = [grid.cost(q[0], q[1], self.tf_buffer) for q in pts]
                costs = [c for c in costs if c is not None]
                if len(costs) >= 8:
                    frac = sum(1 for c in costs if c >= 99) / len(costs)
                    self.ghost[name].append(frac)
                    if frac > self.ghost_worst[name][0]:
                        self.ghost_worst[name] = (frac, round(x, 2), round(y, 2),
                                                  round(t - ts, 1),
                                                  round(math.hypot(x - c2[0], y - c2[1]), 2),
                                                  tuple(round(v, 2) for v in p1[:2]))

    # --------------------------------------------------------------- yardımcı
    def _check(self, name, ok, detail=''):
        self.results.append(bool(ok))
        text = f"[{'PASS' if ok else 'FAIL'}] {name}{' - ' + detail if detail else ''}"
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        return ok

    def _spin_until(self, cond, sim_timeout):
        t0 = self.get_clock().now()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
            now = self.get_clock().now()
            if t0.nanoseconds == 0:      # /clock henüz gelmedi: süre ilk saatten başlar
                t0 = now
            if (now - t0).nanoseconds * 1e-9 > sim_timeout:
                return False
        return False

    def _wait_future(self, fut, timeout=10.0):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def _set_battery(self, robot, value):
        cli = self.create_client(SetParameters, f'/{robot}/agent_card_publisher/set_parameters')
        if not cli.wait_for_service(timeout_sec=5.0):
            return False
        req = SetParameters.Request()
        req.parameters = [ParamMsg(name='battery', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))]
        res = self._wait_future(cli.call_async(req))
        return res is not None and all(r.successful for r in res.results)

    def _goto(self, robot, x, y, yaw):
        if not self.nav[robot].wait_for_server(timeout_sec=30.0):
            return False
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        q = quat_from_yaw(yaw)
        (goal.pose.pose.orientation.x, goal.pose.pose.orientation.y,
         goal.pose.pose.orientation.z, goal.pose.pose.orientation.w) = q
        handle = self._wait_future(self.nav[robot].send_goal_async(goal))
        if handle is None or not handle.accepted:
            return False
        res = self._wait_future(handle.get_result_async(), timeout=180.0)
        return res is not None and res.status == 4

    def _submit(self, pickup, dropoff, desc, priority=0):
        req = SubmitTask.Request()
        for pose, (x, y, yaw) in ((req.pickup, pickup), (req.dropoff, dropoff)):
            pose.header.frame_id = 'map'
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
             pose.pose.orientation.w) = quat_from_yaw(float(yaw))
        req.priority = priority
        req.description = desc
        res = self._wait_future(self.submit.call_async(req))
        return res.task_id if res is not None and res.accepted else None

    def _done(self, task_id, status=TaskStatus.COMPLETED):
        return [a for t, a, s in self.statuses if t == task_id and s == status]

    def _call_override(self, action, agents, reason):
        req = REQ()
        req.agent_ids = agents
        req.action = action
        req.reason = reason
        return self._wait_future(self.override.call_async(req))

    def _ev(self, event, action=None, agent=None):
        return [e for e in self.events if e.event == event
                and (action is None or e.action == action)
                and (agent is None or e.agent_id == agent)]

    # -------------------------------------------------------------- senaryo
    def run(self):
        ok = self._spin_until(lambda: all(r in self.cards for r in self.robots), 60.0)
        ok = ok and self.submit.wait_for_service(timeout_sec=10.0) and \
            self.override.wait_for_service(timeout_sec=10.0)
        if not self._check('Agent Card + dispatcher servisleri', ok):
            return False
        # Tekrarlanan koşularda sanal batarya kritik eşiğin (0.15) altına düşmesin
        ok = all(self._set_battery(r, 0.9) for r in self.robots)
        self._check('Bataryalar 0.9 (tekrarlanabilir başlangıç)', ok)

        # 1) kurulum (sırayla; robotlar görevsiz -> DRPA çatışma kuralı devrede değil)
        s = self.setup
        self.get_logger().info(f'Kurulum: amr_2 -> {s[0:3]}, amr_1 -> {s[3:6]}')
        # Sıra, robotların birbirinin yolunu kapatmayacağı ve uzun dolambaç (AMCL için
        # riskli) gerekmeyecek şekilde seçilir: amr_1 doğudaysa (önceki koşunun sonu)
        # önce amr_1 batıya; değilse (taze başlangıç) önce amr_2 koridordan doğuya.
        p1 = self._pose('amr_1')
        if p1 is not None and p1[0] > 5.0:
            ok = self._goto('amr_1', *s[3:6]) and self._goto('amr_2', *s[0:3])
        else:
            ok = self._goto('amr_2', *s[0:3]) and self._goto('amr_1', *s[3:6])
        if not self._check('Kurulum pozları', ok):
            return False
        self.min_gap, self.collision = math.inf, False
        for k in self.ring_checks:
            self.ring_checks[k].clear()
            self.ghost[k].clear()
            self.ghost_worst[k] = (0.0,)
        self.track2.clear()
        n_events = len(self.events)

        # 2) kafa kafaya
        t1 = self._submit(self.t1[0:3], self.t1[3:6], 'drpa T1 doğuya (koridor)')
        t2 = self._submit(self.t2[0:3], self.t2[3:6], 'drpa T2 batıya (koridor)')
        if not self._check('Görevler kabul edildi', t1 and t2, f'{t1}, {t2}'):
            return False
        done = self._spin_until(lambda: self._done(t1) and self._done(t2), self.timeout)
        self._spin_until(lambda: False, 2.0)
        w1 = sorted({a for t, a, s in self.statuses if t == t1 and s == TaskStatus.WORKING})
        w2 = sorted({a for t, a, s in self.statuses if t == t2 and s == TaskStatus.WORKING})
        self._check('CBAA: T1 -> amr_1, T2 -> amr_2 (karşılıklı hat)',
                    w1 == ['amr_1'] and w2 == ['amr_2'], f'T1={w1} T2={w2}')
        new = self.events[n_events:]
        conflicts = [e for e in new if e.event == DeadlockEvent.CONFLICT]
        traps = [e for e in new if e.event == DeadlockEvent.TRAP]
        self._check('Çatışma veya I_trap tespit edildi', conflicts or traps,
                    'CONFLICT: ' + ', '.join(f'{e.agent_id}<->{e.other_agent_id} '
                                             f'd={e.distance:.2f} {e.reason}'
                                             for e in conflicts)
                    + ' | TRAP: ' + ', '.join(f'{e.agent_id} {e.reason}' for e in traps))
        yields = [e for e in new if e.event == DeadlockEvent.COMMAND and e.action == REQ.YIELD]
        releases = [e for e in new
                    if e.event == DeadlockEvent.COMMAND and e.action == REQ.RELEASE]
        self._check('Öncelik kuralı: amr_2 yol verdi (eşit öncelik, amr_1 < amr_2)',
                    any(e.agent_id == 'amr_2' for e in yields)
                    and not any(e.agent_id == 'amr_1' for e in yields),
                    f'YIELD: {[e.agent_id for e in yields]}')
        self._check('Otomatik RELEASE (d_12 > clear_distance / görev bitti)',
                    any(e.agent_id == 'amr_2' for e in releases),
                    f'RELEASE: {[e.agent_id for e in releases]}')
        self._check('Sanal engel bulutu yayınlandı',
                    all(self.cloud_pts[r] > 0 for r in self.robots), str(self.cloud_pts))
        for name, vals in self.ring_checks.items():
            best = max(vals) if vals else 0.0
            self._check(f'amr_1 {name}_costmap: amr_2 çevresi sanal engelle işaretli',
                        best >= 0.9, f'en iyi oran={best:.2f}, örnek={len(vals)}')
        self._spin_until(lambda: False, 8.0)      # komşu uzaklaştıktan sonra son durum
        ghosts, isolated = self._final_ghost_cells()
        if isolated:
            self.get_logger().info(
                f'amr_1 global_costmap: {len(isolated)} izole statik-dışı lethal küme '
                f'(< 5 hücre; tekil lidar noktası, DRPA diski değil): '
                f'(lethal, x, y) = {isolated[:6]}')
        self._check('amr_1 global_costmap son durum (get_costmap): DRPA disk kalıntısı yok '
                    '(>= 5 lethal hücrelik bağlı küme)', ghosts == [],
                    f'kalıntı kümeler={ghosts[:6] if ghosts is not None else "okunamadı"}, '
                    f'izole={len(isolated) if isolated is not None else "?"}')
        for name, vals in self.ghost.items():
            worst = max(vals) if vals else 0.0
            self._check(f'amr_1 {name}_costmap: amr_2 arkasında hayalet iz yok',
                        vals and worst <= 0.1,
                        f'eski konumlarda en kötü işaretli oran={worst:.2f}, örnek={len(vals)}'
                        f' (en kötü: oran, x, y, yaş s, amr_2 uzaklığı, amr_1 = '
                        f'{self.ghost_worst[name]})')
        src = 'Gazebo gerçek poz' if self.truth.available else 'TF/AMCL'
        self._check('Çarpışma yok (footprint çokgenleri kesişmedi)', not self.collision,
                    f'en küçük boşluk={self.min_gap:.3f} m (negatif = footprint '
                    f'iç içe geçme derinliği; {src})')
        self.get_logger().info('AMCL konum hatası (en büyük, Gazebo\'ya göre): ' + ', '.join(
            f'{r}={e:.2f} m' for r, e in self.max_loc_error.items()))
        self._check('İki görev de COMPLETED', done,
                    f'T1={self._done(t1)} T2={self._done(t2)}')

        # 3) manuel HOLD -> RELEASE
        t3 = self._submit((0.8, 1.2, math.pi), (-2.0, 1.2, math.pi), 'drpa T3 override')
        ok = self._spin_until(lambda: any(t == t3 and s == TaskStatus.WORKING
                                          for t, _, s in self.statuses), 30.0)
        agent = next((a for t, a, s in self.statuses
                      if t == t3 and s == TaskStatus.WORKING), None)
        if not self._check('T3 bir ajana atandı', ok and agent, str(agent)):
            return False
        # dropoff bacağında, hareket halindeyken HOLD
        self._spin_until(lambda: self.cards[agent][1].get('mode') == 'navigating'
                         and (self.cards[agent][1].get('goal') or [0])[0] < -1.0, 60.0)
        self._spin_until(lambda: False, 2.0)
        res = self._call_override(REQ.HOLD, [agent], 'e2e test')
        self._check('Override HOLD kabul', res is not None and res.success,
                    res.message if res else 'yanıt yok')
        held = self._spin_until(lambda: self.cards[agent][1].get('mode') == 'hold', 5.0)
        self._spin_until(lambda: False, 1.5)        # yavaşlama
        p0 = self._pose(agent)
        self._spin_until(lambda: False, 4.0)
        p1 = self._pose(agent)
        moved = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        card = self.cards[agent][0]
        self._check('HOLD: robot durdu, görev korunuyor',
                    held and moved < 0.05 and card.state == AgentCard.STATE_BUSY
                    and card.current_task_id == t3 and not self._done(t3, TaskStatus.FAILED),
                    f'mod={self.cards[agent][1].get("mode")} 4 s hareket={moved:.3f} m '
                    f'görev={card.current_task_id}')
        res = self._call_override(REQ.RELEASE, [agent], 'e2e test')
        self._check('Override RELEASE kabul', res is not None and res.success,
                    res.message if res else 'yanıt yok')
        done3 = self._spin_until(lambda: self._done(t3), 240.0)
        self._spin_until(lambda: False, 2.0)
        self._check('RELEASE sonrası T3 COMPLETED', done3, str(self._done(t3)))

        # 4) SQLite
        db = FleetDatabase(os.path.expanduser(self.db_path))
        rows = db.deadlock_events()
        db.close()
        summary = {}
        for r in rows:
            key = f"{r['event']}:{r['action']}" if r['action'] else r['event']
            summary.setdefault(key, set()).add(r['agent_id'])
        self.get_logger().info('deadlock_events: ' + ', '.join(
            f'{k}{sorted(v)}' for k, v in sorted(summary.items())))
        need = ['CONFLICT', 'OVERRIDE:HOLD', 'OVERRIDE:RELEASE', 'COMMAND:HOLD',
                'COMMAND:RELEASE', 'COMMAND:YIELD']
        have = {k.split(':')[0] if k.startswith('CONFLICT') else k for k in summary}
        self._check('SQLite deadlock_events kayıtları', all(n in have for n in need),
                    f'eksik: {[n for n in need if n not in have]}')
        return all(self.results)


def main():
    rclpy.init()
    node = DrpaE2ETest()
    ok = False
    try:
        ok = node.run()
    finally:
        node.get_logger().info(f'SONUÇ: {sum(node.results)}/{len(node.results)} kontrol geçti')
        node.truth.close()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
