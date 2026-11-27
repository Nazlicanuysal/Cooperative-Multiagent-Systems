"""
Dağıtık CBAA ajanı (robot başına, /amr_X isim uzayında).

Her round_period'da (sim zamanı):
  1. d_ij: açık görevlerin alış noktalarına Nav2 rota uzunluğu
     (/amr_X/compute_path_to_pose). Rota yoksa d_ij = -1 ve c_ij = 0.
  2. Açık artırma: c_ij = w1 * exp(-alpha * d_ij) + w2 * B_i
     Yalnızca STATE_IDLE ve B_i > critical_battery iken teklif verilir.
  3. Uzlaşma:     y_ij(t) = max_{k in N_i U {i}} y_kj(t-1)
     N_i: Agent Card'ı taze olan diğer ajanlar (/fleet/agent_cards).
  4. Kendi vektörü /fleet/cbaa_bids'e yayınlanır.
  5. y/z vektörü 2 x |N_i U {i}| tur boyunca değişmez ve tüm komşular aynı
     vektörü yayınlarsa kazanan ajan görevi yürütür:
     WORKING -> pickup -> (bekleme) -> dropoff -> COMPLETED / FAILED
     ve sonucu /fleet/report_task_result ile SQL'e yazdırır.

Bekletme (pause) nedenleri: Global E-Stop, HOLD, YIELD. Herhangi biri aktifken
Nav2 hedefi iptal edilir; tümü kalkınca mevcut bacak kaldığı yerden yeniden
gönderilir (görev kaybedilmez).

Kilitlenme komutları (/amr_X/deadlock_command, amr_msgs/srv/DeadlockOverride;
DRPA düğümü ve Dispatcher'ın /fleet/deadlock_override servisi kullanır):
  HOLD    : hedefi iptal et, görevi tutarak bekle
  RELEASE : HOLD/YIELD'i kaldır, bacağı yeniden gönder
  YIELD   : hedefi iptal et ve kenara çekil: önce sağa, olmazsa sola
            (yield_side_m yanal, yield_forward_m ileri, yield_yaw_offset dönük);
            aday footprint'i global costmap'te (get_costmap) boş ve kazanana
            >= yield_min_other_distance olmalı; yoksa yield_backup_m geri çekil;
            RELEASE'e veya yield_timeout'a kadar bekle
            (priority_agent kendisiyse yok sayılır)
  REPLAN  : bacağı taze costmap ile yeniden başlat
"""

import math

from action_msgs.msg import GoalStatus
from amr_msgs.msg import (AgentCard, CbaaBid, DeadlockEvent, FleetEStop, TaskAnnouncement,
                          TaskStatus)
from amr_msgs.srv import DeadlockOverride, ReportTaskResult
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose
from nav2_msgs.srv import GetCostmap
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String

from fleet_manager.cbaa_core import BID_EPS, CbaaState, path_length
from fleet_manager.drpa_core import choose_yield_pose
from fleet_manager.fleet_common import (ACTION_NAMES, agent_status_json, QOS_ESTOP,
                                        QOS_LATCHED, QOS_RELIABLE, SRV_DEADLOCK_COMMAND,
                                        SRV_REPORT_RESULT, TOPIC_AGENT_CARDS,
                                        TOPIC_AGENT_STATUS, TOPIC_CBAA_BIDS,
                                        TOPIC_DEADLOCK_EVENTS, TOPIC_ESTOP,
                                        TOPIC_TASK_ANNOUNCEMENTS, TOPIC_TASK_STATUS,
                                        TOPIC_BRIDGE_ESTOP_STATE)

CLOSED_STATUSES = (TaskStatus.WORKING, TaskStatus.COMPLETED, TaskStatus.FAILED,
                   TaskStatus.CANCELED)


class CbaaAgent(Node):

    def __init__(self):
        super().__init__('cbaa_agent')
        ns_agent = self.get_namespace().strip('/')
        self.agent_id = self.declare_parameter('agent_id', ns_agent).value or ns_agent
        if not self.agent_id:
            raise RuntimeError('agent_id boş: düğümü amr_X isim uzayında çalıştırın')
        p = self.declare_parameter
        self.w1 = float(p('w1', 0.7).value)
        self.w2 = float(p('w2', 0.3).value)
        self.alpha = float(p('alpha', 0.2).value)
        self.critical_battery = float(p('critical_battery', 0.15).value)
        self.round_period = float(p('round_period', 0.5).value)
        self.card_timeout = float(p('card_timeout', 3.0).value)
        self.min_stable_rounds = int(p('min_stable_rounds', 3).value)
        self.replan_distance = float(p('replan_distance', 0.5).value)
        self.path_timeout = float(p('path_timeout', 5.0).value)
        self.pickup_dwell = float(p('pickup_dwell', 2.0).value)
        self.planner_id = p('planner_id', '').value
        self.yield_backup_m = float(p('yield_backup_m', 0.3).value)
        self.yield_backup_speed = float(p('yield_backup_speed', 0.1).value)
        self.yield_timeout = float(p('yield_timeout', 30.0).value)
        self.yield_side_m = float(p('yield_side_m', 0.9).value)
        self.yield_forward_m = float(p('yield_forward_m', 0.3).value)
        self.yield_yaw_offset = float(p('yield_yaw_offset', 0.5).value)
        self.yield_min_other_distance = float(p('yield_min_other_distance', 1.2).value)
        self.max_leg_retries = int(p('max_leg_retries', 3).value)
        self.leg_retry_delay = float(p('leg_retry_delay', 3.0).value)

        self.cbaa = CbaaState(self.agent_id)
        self.announcements = {}     # task_id -> TaskAnnouncement
        self.closed = set()         # WORKING/COMPLETED/... olan görevler
        self.cards = {}             # agent_id -> (AgentCard, alındığı zaman)
        self.bids = {}              # agent_id -> (CbaaBid, alındığı zaman)
        self.iteration = 0
        self.stable_rounds = 0
        self.pauses = set()         # {'estop', 'hold', 'yield'}

        self.path_inflight = None   # (task_id, başlangıç zamanı, future/handle)
        self.d_pose = None          # d_ij'lerin hesaplandığı konum

        self.task = None            # yürütülen görev bilgileri (dict)
        self.nav_handle = None
        self.nav_seq = 0            # her gönderimde artar; eski sonuçlar yok sayılır
        self.dwell_timer = None
        self.yield_timer = None
        self.backup_handle = None
        self.retry_timer = None

        self.pub_bids = self.create_publisher(CbaaBid, TOPIC_CBAA_BIDS, QOS_RELIABLE)
        self.pub_status = self.create_publisher(TaskStatus, TOPIC_TASK_STATUS, QOS_RELIABLE)
        self.pub_agent_status = self.create_publisher(String, TOPIC_AGENT_STATUS, QOS_LATCHED)
        self.create_subscription(TaskAnnouncement, TOPIC_TASK_ANNOUNCEMENTS,
                                 self._on_announce, QOS_RELIABLE)
        self.create_subscription(TaskStatus, TOPIC_TASK_STATUS, self._on_task_status,
                                 QOS_RELIABLE)
        self.create_subscription(CbaaBid, TOPIC_CBAA_BIDS, self._on_bid, QOS_RELIABLE)
        self.create_subscription(AgentCard, TOPIC_AGENT_CARDS, self._on_card, QOS_RELIABLE)
        self.estop_sources = set()  # {'fleet', 'bridge'}
        self.create_subscription(FleetEStop, TOPIC_ESTOP, self._on_estop, QOS_ESTOP)
        self.create_subscription(FleetEStop, TOPIC_BRIDGE_ESTOP_STATE, self._on_bridge_estop,
                                 QOS_LATCHED)
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.backup_client = ActionClient(self, BackUp, 'backup')
        self.costmap_client = self.create_client(GetCostmap, 'global_costmap/get_costmap')
        self.report_client = self.create_client(ReportTaskResult, SRV_REPORT_RESULT)
        self.pub_events = self.create_publisher(DeadlockEvent, TOPIC_DEADLOCK_EVENTS,
                                                QOS_RELIABLE)
        self.create_service(DeadlockOverride, SRV_DEADLOCK_COMMAND, self._on_command)

        self._publish_agent_status()
        self.create_timer(self.round_period, self._round)
        self.create_timer(0.5, self._track_distance)   # görev sırasında kat edilen yol
        self.get_logger().info(
            f'{self.agent_id}: CBAA ajanı hazır (w1={self.w1}, w2={self.w2}, '
            f'alpha={self.alpha}, kritik batarya={self.critical_battery})')

    # ================================================================ girdiler
    def _now(self):
        return self.get_clock().now()

    def _on_announce(self, msg):
        if msg.task_id in self.closed or msg.task_id in self.announcements:
            return
        self.announcements[msg.task_id] = msg
        self.cbaa.add_task(msg.task_id)
        self.get_logger().info(f'{self.agent_id}: yeni görev {msg.task_id}')

    def _on_task_status(self, msg):
        if msg.status in CLOSED_STATUSES and msg.task_id not in self.closed:
            self.closed.add(msg.task_id)
            self.cbaa.remove_task(msg.task_id)
            self.stable_rounds = 0

    def _on_bid(self, msg):
        if msg.agent_id != self.agent_id:
            self.bids[msg.agent_id] = (msg, self._now())

    def _on_card(self, msg):
        self.cards[msg.agent_id] = (msg, self._now())

    def _on_estop(self, msg):
        self._set_estop_source('fleet', msg.engaged)

    def _on_bridge_estop(self, msg):
        """stm32_bridge kilidi (yerel e_stop, global, MCU kalp atışı; reset'e kadar)."""
        self._set_estop_source('bridge', msg.engaged)

    def _set_estop_source(self, source, engaged):
        before = bool(self.estop_sources)
        if engaged:
            self.estop_sources.add(source)
        else:
            self.estop_sources.discard(source)
        after = bool(self.estop_sources)
        if after == before:
            return
        if after:
            self.get_logger().warn(f'{self.agent_id}: E-STOP ({source}) -> navigasyon iptal')
            self._pause('estop')
        else:
            self.get_logger().info(f'{self.agent_id}: E-Stop serbest -> devam')
            self._resume('estop')

    # ================================================================ yardımcı
    def _fresh(self, stamp_time, timeout):
        return self._now() - stamp_time < Duration(seconds=timeout)

    def _own_card(self):
        entry = self.cards.get(self.agent_id)
        if entry is None or not self._fresh(entry[1], self.card_timeout):
            return None
        return entry[0]

    def _card_can_bid(self, card):
        return card.state == AgentCard.STATE_IDLE and card.battery > self.critical_battery

    def _can_bid(self):
        card = self._own_card()
        return (self.task is None and 'estop' not in self.pauses and card is not None
                and self._card_can_bid(card))

    def _neighbors(self):
        return {a for a, (_, t) in self.cards.items()
                if a != self.agent_id and self._fresh(t, self.card_timeout)}

    def _eligible(self, neighbors):
        """Kazanan olarak kabul edilen ajanlar (bayat teklifleri ayıklamak için)."""
        el = {a for a in neighbors if self._card_can_bid(self.cards[a][0])}
        if self._can_bid():
            el.add(self.agent_id)
        return el

    def mode(self):
        """Return the agent mode: idle/navigating/dwell/hold/yield/estop (DRPA girdisi)."""
        if self.task is None:
            return 'estop' if 'estop' in self.pauses else 'idle'
        for reason in ('estop', 'hold', 'yield'):
            if reason in self.pauses:
                return reason
        return 'dwell' if self.task['leg'] == 'dwell' else 'navigating'

    def _publish_agent_status(self):
        if self.task is None:
            state, task_id, priority, goal = AgentCard.STATE_IDLE, '', 0, None
        else:
            state, task_id = AgentCard.STATE_BUSY, self.task['id']
            priority = int(self.task['ann'].priority)
            leg = 'pickup' if self.task['leg'] in ('pickup', 'dwell') else 'dropoff'
            pos = getattr(self.task['ann'], leg).pose.position
            goal = (pos.x, pos.y)
        self.pub_agent_status.publish(String(data=agent_status_json(
            state, task_id, self.mode(), priority, goal)))

    # ======================================================== d_ij (Nav2 rota)
    def _distances_ready(self):
        return all(j in self.cbaa.d for j in self.cbaa.tasks)

    def _maybe_invalidate_distances(self, card):
        if self.d_pose is None or self.cbaa.assigned is not None:
            return
        if math.hypot(card.pose.x - self.d_pose[0], card.pose.y - self.d_pose[1]) \
                > self.replan_distance:
            self.cbaa.clear_bids()
            self.d_pose = None

    def _request_distance(self, card):
        if self.path_inflight is not None:
            task_id, started, _ = self.path_inflight
            if self._fresh(started, self.path_timeout):
                return
            self.get_logger().warn(f'{self.agent_id}: {task_id} rota isteği zaman aşımı')
            self._store_distance(task_id, -1.0, card)
            self.path_inflight = None
        pending = [j for j in self.cbaa.tasks if j not in self.cbaa.d]
        if not pending:
            return
        if not self.path_client.server_is_ready():
            return
        task_id = pending[0]
        goal = ComputePathToPose.Goal()
        goal.goal = self.announcements[task_id].pickup
        goal.planner_id = self.planner_id
        goal.use_start = False      # başlangıç = robotun mevcut konumu
        fut = self.path_client.send_goal_async(goal)
        self.path_inflight = (task_id, self._now(), fut)
        fut.add_done_callback(lambda f, j=task_id: self._on_path_goal(j, f))

    def _on_path_goal(self, task_id, fut):
        handle = fut.result()
        if handle is None or not handle.accepted:
            self._finish_distance(task_id, -1.0)
            return
        handle.get_result_async().add_done_callback(
            lambda f, j=task_id: self._on_path_result(j, f))

    def _on_path_result(self, task_id, fut):
        res = fut.result()
        d = -1.0
        if res is not None and res.status == GoalStatus.STATUS_SUCCEEDED:
            poses = res.result.path.poses
            if poses:   # boş yol = rota yok
                d = path_length([(p.pose.position.x, p.pose.position.y) for p in poses])
        self._finish_distance(task_id, d)

    def _finish_distance(self, task_id, d):
        if self.path_inflight is None or self.path_inflight[0] != task_id:
            return   # zaman aşımına uğramış eski istek
        self.path_inflight = None
        card = self._own_card()
        if card is not None:
            self._store_distance(task_id, d, card)

    def _store_distance(self, task_id, d, card):
        if task_id not in self.cbaa.tasks:
            return
        self.cbaa.set_bid(task_id, d, card.battery, self.w1, self.w2, self.alpha)
        self.d_pose = (card.pose.x, card.pose.y)
        self.get_logger().info(
            f'{self.agent_id}: {task_id} d_ij={d:.2f} m B_i={card.battery:.3f} '
            f'c_ij={self.cbaa.c[task_id]:.4f}')

    def _refresh_bids_battery(self, card):
        """B_i değiştikçe c_ij'yi güncelle (d_ij aynı kalır)."""
        if self.cbaa.assigned is not None:
            return
        for j, d in list(self.cbaa.d.items()):
            self.cbaa.set_bid(j, d, card.battery, self.w1, self.w2, self.alpha)

    # ================================================================ CBAA turu
    def _round(self):
        self.iteration += 1
        neighbors = self._neighbors()
        can_bid = self._can_bid()
        card = self._own_card()

        if can_bid and card is not None:
            self._maybe_invalidate_distances(card)
            self._request_distance(card)
            self._refresh_bids_battery(card)

        # 1. faz: açık artırma (tüm d_ij'ler hazır olmadan seçim yapılmaz)
        if not can_bid:
            self.cbaa.auction(False)
        elif self._distances_ready():
            chosen = self.cbaa.auction(True)
            if chosen:
                self.get_logger().info(
                    f'{self.agent_id}: teklif {chosen} c_ij={self.cbaa.c[chosen]:.4f}')

        # 2. faz: uzlaşma, komşuların son (t-1) vektörleri ile
        nb_vectors = []
        for a in neighbors:
            entry = self.bids.get(a)
            if entry is None or not self._fresh(entry[1], self.card_timeout):
                continue
            msg = entry[0]
            nb_vectors.append((dict(zip(msg.task_ids, msg.winning_bids)),
                               dict(zip(msg.task_ids, msg.winning_agents))))
        changed = self.cbaa.update(nb_vectors, self._eligible(neighbors))

        agreed = len(nb_vectors) == len(neighbors) and all(
            self._agrees(y, z) for y, z in nb_vectors)
        self.stable_rounds = 0 if (changed or not agreed) else self.stable_rounds + 1

        self._publish_bids()

        needed = max(self.min_stable_rounds, 2 * (len(neighbors) + 1))
        j = self.cbaa.assigned
        if (j is not None and can_bid and self.stable_rounds >= needed
                and self.cbaa.winner_of(j) == self.agent_id):
            self._start_task(j)

    def _agrees(self, y, z):
        for j in self.cbaa.tasks:
            if z.get(j, '') != self.cbaa.z.get(j, ''):
                return False
            if abs(y.get(j, 0.0) - self.cbaa.y.get(j, 0.0)) > BID_EPS:
                return False
        return True

    def _publish_bids(self):
        msg = CbaaBid()
        msg.header.stamp = self._now().to_msg()
        msg.agent_id = self.agent_id
        msg.iteration = self.iteration
        msg.task_ids = list(self.cbaa.tasks)
        msg.winning_bids = [float(self.cbaa.y.get(j, 0.0)) for j in msg.task_ids]
        msg.winning_agents = [self.cbaa.z.get(j, '') for j in msg.task_ids]
        msg.own_bids = [float(self.cbaa.c.get(j, 0.0)) for j in msg.task_ids]
        msg.path_lengths = [float(self.cbaa.d.get(j, -1.0)) for j in msg.task_ids]
        self.pub_bids.publish(msg)

    # ============================================================ yürütme
    def _publish_status(self, task_id, status, message=''):
        msg = TaskStatus()
        msg.header.stamp = self._now().to_msg()
        msg.task_id = task_id
        msg.agent_id = self.agent_id
        msg.status = status
        msg.message = message
        self.pub_status.publish(msg)

    def _start_task(self, task_id):
        ann = self.announcements[task_id]
        bid = self.cbaa.c.get(task_id, 0.0)
        self.get_logger().info(
            f'{self.agent_id}: İHALE KAZANILDI {task_id} (c_ij={bid:.4f}, '
            f'd_ij={self.cbaa.d.get(task_id, -1):.2f} m) -> yürütülüyor')
        self.closed.add(task_id)
        self.cbaa.remove_task(task_id)
        card = self._own_card()
        self.task = {'id': task_id, 'ann': ann, 'leg': 'pickup', 'start': self._now(),
                     'last_pose': (card.pose.x, card.pose.y) if card else None,
                     'distance': 0.0, 'retries': 0}
        self._publish_status(task_id, TaskStatus.WORKING, f'c_ij={bid:.4f}')
        self._publish_agent_status()
        self._send_leg()

    def _track_distance(self):
        if self.task is None:
            return
        card = self._own_card()
        if card is None:
            return
        if self.task['last_pose'] is not None:
            self.task['distance'] += math.hypot(card.pose.x - self.task['last_pose'][0],
                                                card.pose.y - self.task['last_pose'][1])
        self.task['last_pose'] = (card.pose.x, card.pose.y)

    # ------------------------------------------------------------ Nav2 hedefi
    def _stop_nav(self):
        """Aktif hedefi iptal et; bekleyen geri çağrıları geçersiz kıl."""
        self.nav_seq += 1
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()
            self.nav_handle = None

    def _send_leg(self):
        if self.task is None or self.task['leg'] not in ('pickup', 'dropoff') or self.pauses:
            return
        leg = self.task['leg']
        goal = NavigateToPose.Goal()
        goal.pose = getattr(self.task['ann'], leg)
        goal.pose.header.stamp = self._now().to_msg()
        if not self.nav_client.server_is_ready():   # callback içinde bloklama yok
            self._finish_task(TaskStatus.FAILED, 'navigate_to_pose sunucusu yok')
            return
        self._stop_nav()
        seq = self.nav_seq
        self.get_logger().info(
            f"{self.agent_id}: {self.task['id']} -> {leg} "
            f'({goal.pose.pose.position.x:.2f}, {goal.pose.pose.position.y:.2f})')
        self.nav_client.send_goal_async(goal).add_done_callback(
            lambda f, seq=seq, leg=leg: self._on_nav_goal(seq, leg, f))
        self._publish_agent_status()

    def _on_nav_goal(self, seq, leg, fut):
        handle = fut.result()
        if seq != self.nav_seq:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()   # bu arada bekletildi / yeniden planlandı
            return
        if handle is None or not handle.accepted:
            self._finish_task(TaskStatus.FAILED, f'{leg} hedefi reddedildi')
            return
        self.nav_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, seq=seq, leg=leg: self._on_nav_result(seq, leg, f))

    def _on_nav_result(self, seq, leg, fut):
        if seq != self.nav_seq or self.task is None:
            return   # iptal edilmiş eski hedef (HOLD/YIELD/REPLAN/E-Stop)
        status = fut.result().status
        self.nav_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.task['retries'] = 0
            if leg == 'pickup':
                self.task['leg'] = 'dwell'
                self.get_logger().info(
                    f"{self.agent_id}: {self.task['id']} alındı, {self.pickup_dwell:.1f} s "
                    'yükleme')
                self.dwell_timer = self.create_timer(self.pickup_dwell, self._after_dwell)
                self._publish_agent_status()
            else:
                self._finish_task(TaskStatus.COMPLETED, 'İş Tamamlandı')
        elif self.task['retries'] < self.max_leg_retries:
            self.task['retries'] += 1
            self.get_logger().warn(
                f"{self.agent_id}: {leg} navigasyonu başarısız ({status}); "
                f"{self.leg_retry_delay:.0f} s sonra yeniden deneme "
                f"{self.task['retries']}/{self.max_leg_retries}")
            self._cancel_retry()
            self.retry_timer = self.create_timer(self.leg_retry_delay, self._retry_leg)
        else:
            self._finish_task(TaskStatus.FAILED, f'{leg} navigasyonu başarısız ({status})')

    def _cancel_retry(self):
        if self.retry_timer is not None:
            self.retry_timer.cancel()
            self.destroy_timer(self.retry_timer)
            self.retry_timer = None

    def _retry_leg(self):
        self._cancel_retry()
        self._send_leg()            # bekletme varsa _resume gönderir

    def _after_dwell(self):
        self.dwell_timer.cancel()
        self.destroy_timer(self.dwell_timer)
        self.dwell_timer = None
        if self.task is None:
            return
        self.task['leg'] = 'dropoff'
        self._publish_agent_status()
        self._send_leg()            # bekletme varsa _resume gönderir

    # ------------------------------------------------------ bekletme / devam
    def _pause(self, reason):
        first = not self.pauses
        self.pauses.add(reason)
        if first and self.task is not None:
            self._stop_nav()
        self._publish_agent_status()

    def _resume(self, reason):
        self.pauses.discard(reason)
        if reason == 'yield':
            self._cancel_yield()
        self._publish_agent_status()
        if not self.pauses:
            self._send_leg()

    def _cancel_yield(self):
        if self.yield_timer is not None:
            self.yield_timer.cancel()
            self.destroy_timer(self.yield_timer)
            self.yield_timer = None
        if self.backup_handle is not None:
            self.backup_handle.cancel_goal_async()
            self.backup_handle = None

    def _yield_timeout(self):
        self.get_logger().warn(f'{self.agent_id}: YIELD zaman aşımı -> devam')
        self._resume('yield')

    # ---------------------------------------------------- kenara çekilme
    def _start_yield_maneuver(self, other_agent=''):
        """Kenara çekil: global costmap'te footprint'i boş, kazanandan uzak poz seç."""
        if 'yield' not in self.pauses:
            return
        card = self._own_card()
        if card is None or self.yield_side_m <= 0.0 or \
                not self.costmap_client.service_is_ready():
            self.get_logger().warn(f'{self.agent_id}: kenara çekilme yok -> geri çekilme')
            self._start_backup()
            return
        own_pose = (card.pose.x, card.pose.y, card.pose.theta)
        entry = self.cards.get(other_agent)
        other_pose = None
        if entry is not None and self._fresh(entry[1], self.card_timeout):
            o = entry[0].pose
            other_pose = (o.x, o.y, o.theta)
        lateral = tuple(v for v in (self.yield_side_m, self.yield_side_m - 0.2,
                                    self.yield_side_m - 0.4) if v >= 0.3)

        def on_costmap(fut):
            if 'yield' not in self.pauses:
                return
            res = fut.result()
            if res is None:
                self._start_backup()
                return
            cm = res.map
            md = cm.metadata
            ox, oy = md.origin.position.x, md.origin.position.y
            r, w, h = md.resolution, md.size_x, md.size_y

            def cost_at(x, y):
                cx, cy = int((x - ox) / r), int((y - oy) / r)
                if 0 <= cx < w and 0 <= cy < h:
                    return cm.data[cy * w + cx]
                return None
            cand = choose_yield_pose(own_pose, other_pose, cost_at,
                                     min_other_distance=self.yield_min_other_distance,
                                     lateral=lateral, forward=self.yield_forward_m,
                                     yaw_offset=self.yield_yaw_offset)
            if cand is None:
                self.get_logger().warn(
                    f'{self.agent_id}: costmap\'te boş kenar yok -> geri çekilme')
                self._start_backup()
                return
            name, gx, gy, gth = cand
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self._now().to_msg()
            pose.pose.position.x, pose.pose.position.y = gx, gy
            pose.pose.orientation.z = math.sin(gth / 2.0)
            pose.pose.orientation.w = math.cos(gth / 2.0)
            self._send_yield_goal(name, pose)
        self.costmap_client.call_async(GetCostmap.Request()).add_done_callback(on_costmap)

    def _send_yield_goal(self, side, pose):
        self._stop_nav()
        seq = self.nav_seq
        self.get_logger().info(
            f'{self.agent_id}: YIELD -> {side} tarafa çekiliyor '
            f'({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})')
        goal = NavigateToPose.Goal()
        goal.pose = pose

        def on_result(fut):
            if seq != self.nav_seq:
                return
            self.nav_handle = None
            if fut.result().status != GoalStatus.STATUS_SUCCEEDED and 'yield' in self.pauses:
                self.get_logger().warn(f'{self.agent_id}: kenara çekilme başarısız -> geri')
                self._start_backup()

        def on_goal(fut):
            handle = fut.result()
            if seq != self.nav_seq:
                if handle is not None and handle.accepted:
                    handle.cancel_goal_async()
                return
            if handle is None or not handle.accepted:
                self._start_backup()
                return
            self.nav_handle = handle
            handle.get_result_async().add_done_callback(on_result)
        self.nav_client.send_goal_async(goal).add_done_callback(on_goal)

    def _start_backup(self):
        if self.yield_backup_m <= 0.0 or not self.backup_client.server_is_ready():
            return
        goal = BackUp.Goal()
        goal.target.x = float(self.yield_backup_m)
        goal.speed = float(self.yield_backup_speed)
        goal.time_allowance.sec = int(self.yield_backup_m / self.yield_backup_speed) + 5

        def on_goal(fut):
            handle = fut.result()
            if handle is not None and handle.accepted:
                if 'yield' in self.pauses:
                    self.backup_handle = handle
                else:
                    handle.cancel_goal_async()
        self.backup_client.send_goal_async(goal).add_done_callback(on_goal)

    # ------------------------------------------------- kilitlenme komutları
    def _on_command(self, req, res):
        action = ACTION_NAMES.get(req.action, str(req.action))
        res.success, res.message = True, action
        if req.action == DeadlockOverride.Request.RELEASE:
            for r in ('hold', 'yield'):
                if r in self.pauses:
                    self._resume(r)
            res.message = 'serbest'
        elif req.action == DeadlockOverride.Request.YIELD:
            # Görevsiz (IDLE) ajan da yol verebilir: koridoru kapatan boştaki robot
            # kenara çekilir (görevi olmadığından devam edecek bacak yok).
            if req.priority_agent == self.agent_id:
                res.message = 'geçiş üstünlüğü bende, devam'
            elif 'yield' not in self.pauses:
                self._pause('yield')
                self._start_yield_maneuver(req.priority_agent)
                self.yield_timer = self.create_timer(self.yield_timeout, self._yield_timeout)
                res.message = f'yol veriliyor ({req.priority_agent or "?"} geçsin)'
        elif self.task is None:
            res.success, res.message = False, 'aktif görev yok'
        elif req.action == DeadlockOverride.Request.HOLD:
            self._pause('hold')
            res.message = 'beklemede (görev korunuyor)'
        elif req.action == DeadlockOverride.Request.REPLAN:
            if self.pauses or self.task['leg'] not in ('pickup', 'dropoff'):
                res.message = 'bekletmede/yüklemede: yeniden planlama devamda yapılacak'
            else:
                self._send_leg()
                res.message = 'bacak yeniden planlandı'
        else:
            res.success, res.message = False, f'bilinmeyen komut {req.action}'
        self.get_logger().info(
            f'{self.agent_id}: komut {action} ({req.reason}) -> {res.message} '
            f'[mod={self.mode()}]')
        if res.success:
            self._publish_event(req.action, req.reason, req.priority_agent)
        return res

    def _publish_event(self, action, reason, other=''):
        ev = DeadlockEvent()
        ev.header.stamp = self._now().to_msg()
        ev.agent_id = self.agent_id
        ev.other_agent_id = other if other != self.agent_id else ''
        ev.event = DeadlockEvent.COMMAND
        ev.action = action
        ev.reason = reason
        card = self._own_card()
        if card is not None:
            ev.pose = card.pose
        self.pub_events.publish(ev)

    def _finish_task(self, status, message):
        task = self.task
        self._track_distance()
        self.task = None
        self.nav_seq += 1
        self.nav_handle = None
        self._cancel_yield()
        self._cancel_retry()
        self.pauses.discard('hold')
        self.pauses.discard('yield')
        duration = (self._now() - task['start']).nanoseconds * 1e-9
        self._publish_status(task['id'], status, message)
        self.get_logger().info(
            f"{self.agent_id}: {task['id']} {message} ({task['distance']:.2f} m, "
            f'{duration:.1f} s)')
        if self.report_client.service_is_ready():
            req = ReportTaskResult.Request()
            req.task_id = task['id']
            req.agent_id = self.agent_id
            req.status = status
            req.message = message
            req.distance_travelled = float(task['distance'])
            req.duration_sec = float(duration)
            self.report_client.call_async(req)
        else:
            self.get_logger().warn('report_task_result servisi yok; sonuç yalnızca topic')
        self.cbaa.clear_bids()      # konum değişti -> d_ij'ler yeniden hesaplanır
        self.d_pose = None
        self.stable_rounds = 0
        self._publish_agent_status()


def main(args=None):
    rclpy.init(args=args)
    node = CbaaAgent()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
