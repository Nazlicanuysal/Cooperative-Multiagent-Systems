"""
DRPA düğümü (robot başına, /amr_X/drpa): kilitlenme tespiti ve itici sanal engeller.

Her 1/rate saniyede (sim zamanı):
  * Kendi konumu (TF map -> amr_X/base_footprint) ProgressMonitor'a beslenir;
    I_trap yalnızca mode == 'navigating' iken değerlendirilir.
  * Komşular: Agent Card'ı taze olan diğer ajanlar. Konumları TF'den
    (yoksa karttan) okunur; öncelik ve mod card_json'dan gelir.
  * Çatışma: iki ajan da görevliyken gövde merkezleri arası d_12 <
    conflict_distance -> öncelik kuralı. Kaybeden kendi ajanına YIELD gönderir
    (kenara çekilir), d_12 > clear_distance veya diğer ajan görevsiz kalınca
    RELEASE. Kazanan, karşı taraf manevra yaparken mesafe kapanmasın diye
    winner_grace_sec boyunca HOLD'da bekler, sonra kendiliğinden devam eder.
  * Boştaki robot engeli: görevsiz (idle) robotun yanında görevde ilerleyen bir
    komşu idle_yield_sec boyunca d_12 < conflict_distance kalırsa, boştaki robot
    kenara çekilir (YIELD; idle_yield_cooldown_sec boyunca tekrarlanmaz).
  * I_trap = 1: komşu neighbor_radius içindeyse komşu diski trap_repulsive_radius'a
    genişler (bana zaten yol vermiş komşu hariç: açtığı geçiş kapanmasın),
    değilse robotun önüne virtual_obstacle_ttl süreli bir engel basılır;
    her iki durumda da ajana REPLAN gönderilir.
  * /amr_X/virtual_obstacles (PointCloud2, frame 'map', z = obstacle_z) yayınlanır;
    Nav2 global_costmap/local_costmap 'obstacle_layer'ları bu bulutu işaretler.
  * /amr_X/virtual_clearing: artık yayınlanmayan (komşu gitti, TTL doldu) disk
    hücreleri için yalnızca-temizleme bulutu (ClearingTracker). Lidarın göremediği
    yerlerde (raf arkası, dönüşsüz ışın) hayalet engel izi kalmaz.
  * Tüm olaylar /fleet/deadlock_events'e (Dispatcher -> SQLite) yayınlanır.
"""

import json
import math

from amr_msgs.msg import AgentCard, DeadlockEvent
from amr_msgs.srv import DeadlockOverride
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformException, TransformListener

from fleet_manager.drpa_core import (BODY_CENTER_OFFSET, body_center, ClearingTracker,
                                     ConflictTracker, DEFAULT_BASE_RADIUS,
                                     DEFAULT_TRAP_RADIUS,
                                     ProgressMonitor, VirtualObstacleField)
from fleet_manager.fleet_common import (ACTION_NAMES, QOS_LATCHED, QOS_RELIABLE,
                                        SRV_DEADLOCK_COMMAND, TOPIC_AGENT_CARDS,
                                        TOPIC_AGENT_STATUS, TOPIC_DEADLOCK_EVENTS,
                                        TOPIC_VIRTUAL_CLEARING, TOPIC_VIRTUAL_OBSTACLES,
                                        yaw_from_quat)

REQ = DeadlockOverride.Request


class DrpaNode(Node):

    def __init__(self):
        super().__init__('drpa')
        ns_agent = self.get_namespace().strip('/')
        self.agent_id = self.declare_parameter('agent_id', ns_agent).value or ns_agent
        if not self.agent_id:
            raise RuntimeError('agent_id boş: düğümü amr_X isim uzayında çalıştırın')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        rate = float(p('rate', 5.0).value)
        self.card_timeout = float(p('card_timeout', 3.0).value)
        self.neighbor_radius = float(p('neighbor_radius', 2.5).value)
        self.trap_obstacle_ahead = float(p('trap_obstacle_ahead', 1.3).value)
        self.trap_obstacle_radius = float(p('trap_obstacle_radius', 0.35).value)
        self.obstacle_z = float(p('obstacle_z', 0.2).value)
        self.auto_yield = bool(p('auto_yield', True).value)
        self.winner_grace_sec = float(p('winner_grace_sec', 3.0).value)
        self.grace_timer = None
        self.idle_yield_sec = float(p('idle_yield_sec', 5.0).value)
        self.idle_yield_cooldown = float(p('idle_yield_cooldown_sec', 30.0).value)
        self.idle_block_since = {}      # komşu -> boştayken yakınımda olduğu ilk an
        self.idle_yield_until = -math.inf
        body_offset = float(p('body_center_offset', BODY_CENTER_OFFSET).value)
        self.body_offset = body_offset
        self.monitor = ProgressMonitor(
            window_sec=float(p('window_sec', 6.0).value),
            min_progress_m=float(p('min_progress_m', 0.15).value),
            livelock_min_path_m=float(p('livelock_min_path_m', 0.8).value),
            livelock_ratio=float(p('livelock_ratio', 0.3).value),
            rearm_sec=float(p('rearm_sec', 6.0).value),
            goal_exempt_radius=float(p('goal_exempt_radius', 0.5).value))
        self.conflicts = ConflictTracker(float(p('conflict_distance', 1.8).value),
                                         float(p('clear_distance', 2.2).value))
        self.ttl = float(p('virtual_obstacle_ttl', 12.0).value)
        self.field = VirtualObstacleField(
            base_radius=float(p('base_repulsive_radius', DEFAULT_BASE_RADIUS).value),
            trap_radius=float(p('trap_repulsive_radius', DEFAULT_TRAP_RADIUS).value),
            ttl=self.ttl,
            spacing=float(p('point_spacing', 0.05).value),
            body_offset=body_offset,
            own_margin=float(p('own_footprint_margin', 0.05).value),
            pose_margin=float(p('pose_uncertainty_margin', 0.2).value))

        self.clearer = ClearingTracker(hold_sec=float(p('clear_hold_sec', 6.0).value),
                                       resolution=self.field.spacing)
        self.cards = {}            # agent_id -> (AgentCard, json dict, alındığı zaman)
        self.own = {'mode': 'idle', 'priority': 0, 'goal': None, 'task_id': ''}
        self.trapped_until = -math.inf

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(AgentCard, TOPIC_AGENT_CARDS, self._on_card, QOS_RELIABLE)
        self.create_subscription(String, TOPIC_AGENT_STATUS, self._on_status, QOS_LATCHED)
        self.pub_cloud = self.create_publisher(PointCloud2, TOPIC_VIRTUAL_OBSTACLES, 10)
        self.pub_clear = self.create_publisher(PointCloud2, TOPIC_VIRTUAL_CLEARING, 10)
        self.pub_events = self.create_publisher(DeadlockEvent, TOPIC_DEADLOCK_EVENTS,
                                                QOS_RELIABLE)
        self.cmd_client = self.create_client(DeadlockOverride, SRV_DEADLOCK_COMMAND)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'{self.agent_id}: DRPA hazır (pencere={self.monitor.window_sec}s, '
            f'min_ilerleme={self.monitor.min_progress_m}m, çatışma<'
            f'{self.conflicts.conflict_distance}m, serbest>{self.conflicts.clear_distance}m)')

    # ---------------------------------------------------------------- girdiler
    def _on_card(self, msg):
        try:
            extra = json.loads(msg.card_json) if msg.card_json else {}
        except ValueError:
            extra = {}
        self.cards[msg.agent_id] = (msg, extra, self.get_clock().now())

    def _on_status(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        self.own = {'mode': d.get('mode', 'idle'), 'priority': int(d.get('priority', 0)),
                    'goal': d.get('goal'), 'task_id': d.get('task_id', '')}

    def _pose(self, agent_id, card=None):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, f'{agent_id}/base_footprint',
                                                Time())
            tr = t.transform
            return tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation)
        except TransformException:
            if card is not None:
                return card.pose.x, card.pose.y, card.pose.theta
            return None

    def _neighbors(self):
        now = self.get_clock().now()
        out = {}
        for a, (card, extra, t) in self.cards.items():
            if a == self.agent_id or now - t > Duration(seconds=self.card_timeout):
                continue
            pose = self._pose(a, card)
            if pose is not None:
                out[a] = (pose, extra.get('mode', 'idle'), int(extra.get('priority', 0)))
        return out

    # ------------------------------------------------------------------- çıktı
    def _event(self, event, action=DeadlockEvent.ACTION_NONE, reason='', other='',
               pose=None, distance=0.0):
        ev = DeadlockEvent()
        ev.header.stamp = self.get_clock().now().to_msg()
        ev.agent_id = self.agent_id
        ev.other_agent_id = other
        ev.event = event
        ev.action = action
        ev.reason = reason
        if pose is not None:
            ev.pose.x, ev.pose.y, ev.pose.theta = pose
        ev.distance = float(distance)
        self.pub_events.publish(ev)

    def _command(self, action, reason, priority_agent=''):
        if not self.cmd_client.service_is_ready():
            self.get_logger().warn(f'{SRV_DEADLOCK_COMMAND} hazır değil, {action} atlandı')
            return
        req = REQ()
        req.agent_ids = [self.agent_id]
        req.action = action
        req.priority_agent = priority_agent
        req.reason = reason
        fut = self.cmd_client.call_async(req)
        name = ACTION_NAMES.get(action, str(action))
        fut.add_done_callback(lambda f: self.get_logger().info(
            f'{self.agent_id}: {name} -> '
            f'{f.result().message if f.result() else "yanıt yok"}'))

    def _publish_cloud(self, publisher, points):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.map_frame
        z = self.obstacle_z
        publisher.publish(point_cloud2.create_cloud_xyz32(
            header, [(x, y, z) for x, y in points]))

    # ------------------------------------------------------------------- döngü
    def _tick(self):
        t = self.get_clock().now().nanoseconds * 1e-9
        own_pose = self._pose(self.agent_id)
        neighbors = self._neighbors()
        mode = self.own['mode']

        # ---- çatışma / öncelik (gövde merkezleri arası d_12)
        for other in [o for o in self.conflicts.engaged if o not in neighbors]:
            was_yielding = not self.conflicts.engaged[other]
            self.conflicts.forget(other)
            self._event(DeadlockEvent.CLEAR, reason='komşu kayboldu', other=other,
                        pose=own_pose)
            if was_yielding and not self.conflicts.yielding_to():
                self._command(REQ.RELEASE, f'{other} kayboldu')
        if own_pose is not None:
            oc = body_center(*own_pose, self.body_offset)
            for other, (npose, nmode, nprio) in neighbors.items():
                nc = body_center(*npose, self.body_offset)
                d12 = math.hypot(oc[0] - nc[0], oc[1] - nc[1])
                was_yielding = self.conflicts.engaged.get(other) is False
                both_busy = mode != 'idle' and nmode != 'idle'
                ev = self.conflicts.update(self.agent_id, self.own['priority'], other, nprio,
                                           d12, both_busy)
                if ev == 'CONFLICT':
                    go = self.conflicts.engaged[other]
                    winner = self.agent_id if go else other
                    self.get_logger().warn(
                        f'{self.agent_id}: ÇATIŞMA {other} d_12={d12:.2f} m -> '
                        f"{'GEÇ' if go else 'YOL VER'} (öncelik: {winner})")
                    self._event(DeadlockEvent.CONFLICT,
                                DeadlockEvent.ACTION_NONE if go else REQ.YIELD,
                                f'priority -> {winner}', other, own_pose, d12)
                    if not go and self.auto_yield:
                        self._command(REQ.YIELD, f'çatışma: {other} öncelikli', other)
                    elif go and self.auto_yield and self.winner_grace_sec > 0.0:
                        self._start_grace(other)
                self._idle_blocking(t, other, nmode, d12, own_pose)
                if ev == 'CLEAR':
                    self.get_logger().info(
                        f'{self.agent_id}: çatışma bitti ({other}, d_12={d12:.2f} m)')
                    self._event(DeadlockEvent.CLEAR, reason='clear', other=other,
                                pose=own_pose, distance=d12)
                    if was_yielding and self.auto_yield and not self.conflicts.yielding_to():
                        self._command(REQ.RELEASE, f'{other} ile çatışma bitti')

        # ---- I_trap
        if own_pose is not None:
            self.monitor.add(t, own_pose[0], own_pose[1])
            goal = self.own['goal']
            gd = math.hypot(goal[0] - own_pose[0], goal[1] - own_pose[1]) if goal \
                else math.inf
            res = self.monitor.evaluate(t, mode, gd)
            if res.trapped:
                self._on_trap(t, res, own_pose, neighbors, gd)

        # ---- sanal engeller
        trapped = t < self.trapped_until
        # R_rep = R_base + delta_R * I_trap * (1 - peer_yielding)
        # peer_yielding: komşu YIELD/HOLD modunda (card_json) ya da çatışmada bana yol
        # veren taraf (kart henüz güncellenmemiş olabilir)
        yielding = [n[1] in ('yield', 'hold') or self.conflicts.engaged.get(o) is True
                    for o, n in neighbors.items()]
        pts = self.field.points(t, own_pose, [n[0] for n in neighbors.values()], trapped,
                                yielding)
        self._publish_cloud(self.pub_cloud, pts)
        clear = self.clearer.update(t, pts, own_pose[:2] if own_pose is not None else None)
        self._publish_cloud(self.pub_clear, clear)

    def _idle_blocking(self, t, other, nmode, d12, own_pose):
        """Boştayken görevli komşunun yolunu kapatıyorsam kenara çekil."""
        blocking = (self.own['mode'] == 'idle' and nmode == 'navigating'
                    and d12 < self.conflicts.conflict_distance)
        if not blocking:
            self.idle_block_since.pop(other, None)
            return
        since = self.idle_block_since.setdefault(other, t)
        if t - since < self.idle_yield_sec or t < self.idle_yield_until or not self.auto_yield:
            return
        self.idle_yield_until = t + self.idle_yield_cooldown
        self.idle_block_since.pop(other, None)
        self.get_logger().warn(
            f'{self.agent_id}: boştayım ve {other} yolunu kapatıyorum '
            f'(d_12={d12:.2f} m, {self.idle_yield_sec:.0f} s) -> kenara çekil')
        self._event(DeadlockEvent.CONFLICT, REQ.YIELD, 'idle blocking', other, own_pose, d12)
        self._command(REQ.YIELD, f'boştayım, {other} geçsin', other)

    def _start_grace(self, other):
        """Kazanan: karşı taraf kenara çekilirken kısa süre bekle."""
        if self.grace_timer is not None:
            return
        self._command(REQ.HOLD, f'geçiş üstünlüğü: {other} kenara çekiliyor')

        def done():
            self.grace_timer.cancel()
            self.destroy_timer(self.grace_timer)
            self.grace_timer = None
            self._command(REQ.RELEASE, f'bekleme bitti ({self.winner_grace_sec:.0f} s)')
        self.grace_timer = self.create_timer(self.winner_grace_sec, done)

    def _on_trap(self, t, res, own_pose, neighbors, goal_distance):
        self.trapped_until = t + self.ttl
        near = []
        oc = body_center(*own_pose, self.body_offset)
        for other, (npose, _, _) in neighbors.items():
            nc = body_center(*npose, self.body_offset)
            if math.hypot(oc[0] - nc[0], oc[1] - nc[1]) < self.neighbor_radius:
                near.append(other)
        if near:
            detail = f'komşu {near}: itici yarıçap {self.field.trap_radius} m'
        elif goal_distance > self.trap_obstacle_ahead + self.trap_obstacle_radius + 0.3:
            bx, by = self.field.trap_blob_center(own_pose, self.trap_obstacle_ahead)
            self.field.add_trap_blob(t, bx, by, self.trap_obstacle_radius)
            detail = f'yerel minimum: ({bx:.2f}, {by:.2f}) önüne {self.ttl:.0f} s sanal engel'
        else:
            detail = 'hedef çok yakın: sanal engel basılmadı'
        self.get_logger().warn(
            f'{self.agent_id}: I_trap=1 ({res.reason}, net={res.net:.2f} m, '
            f'yol={res.path:.2f} m) -> {detail}, REPLAN')
        self._event(DeadlockEvent.TRAP, REQ.REPLAN, f'{res.reason}: {detail}',
                    near[0] if near else '', own_pose, res.net)
        self._command(REQ.REPLAN, f'I_trap ({res.reason})')


def main(args=None):
    rclpy.init(args=args)
    node = DrpaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
