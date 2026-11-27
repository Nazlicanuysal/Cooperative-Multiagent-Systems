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

Global E-Stop sırasında aktif Nav2 hedefi iptal edilir, serbest bırakılınca
aynı bacak yeniden gönderilir.
"""

import math

from action_msgs.msg import GoalStatus
from amr_msgs.msg import AgentCard, CbaaBid, FleetEStop, TaskAnnouncement, TaskStatus
from amr_msgs.srv import ReportTaskResult
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import String

from fleet_manager.cbaa_core import BID_EPS, CbaaState, path_length
from fleet_manager.fleet_common import (agent_status_json, QOS_ESTOP, QOS_LATCHED,
                                        QOS_RELIABLE, SRV_REPORT_RESULT, TOPIC_AGENT_CARDS,
                                        TOPIC_AGENT_STATUS, TOPIC_CBAA_BIDS, TOPIC_ESTOP,
                                        TOPIC_TASK_ANNOUNCEMENTS, TOPIC_TASK_STATUS)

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

        self.cbaa = CbaaState(self.agent_id)
        self.announcements = {}     # task_id -> TaskAnnouncement
        self.closed = set()         # WORKING/COMPLETED/... olan görevler
        self.cards = {}             # agent_id -> (AgentCard, alındığı zaman)
        self.bids = {}              # agent_id -> (CbaaBid, alındığı zaman)
        self.iteration = 0
        self.stable_rounds = 0
        self.estop = False

        self.path_inflight = None   # (task_id, başlangıç zamanı, future/handle)
        self.d_pose = None          # d_ij'lerin hesaplandığı konum

        self.task = None            # yürütülen görev bilgileri (dict)
        self.nav_handle = None
        self.dwell_timer = None

        self.pub_bids = self.create_publisher(CbaaBid, TOPIC_CBAA_BIDS, QOS_RELIABLE)
        self.pub_status = self.create_publisher(TaskStatus, TOPIC_TASK_STATUS, QOS_RELIABLE)
        self.pub_agent_status = self.create_publisher(String, TOPIC_AGENT_STATUS, QOS_LATCHED)
        self.create_subscription(TaskAnnouncement, TOPIC_TASK_ANNOUNCEMENTS,
                                 self._on_announce, QOS_RELIABLE)
        self.create_subscription(TaskStatus, TOPIC_TASK_STATUS, self._on_task_status,
                                 QOS_RELIABLE)
        self.create_subscription(CbaaBid, TOPIC_CBAA_BIDS, self._on_bid, QOS_RELIABLE)
        self.create_subscription(AgentCard, TOPIC_AGENT_CARDS, self._on_card, QOS_RELIABLE)
        self.create_subscription(FleetEStop, TOPIC_ESTOP, self._on_estop, QOS_ESTOP)
        self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.report_client = self.create_client(ReportTaskResult, SRV_REPORT_RESULT)

        self._set_agent_status(AgentCard.STATE_IDLE)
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
        if msg.engaged == self.estop:
            return
        self.estop = msg.engaged
        if self.task is None:
            return
        if self.estop:
            self.get_logger().warn(f'{self.agent_id}: E-STOP -> navigasyon iptal')
            if self.nav_handle is not None:
                self.nav_handle.cancel_goal_async()
        else:
            self.get_logger().info(f'{self.agent_id}: E-Stop serbest -> bacak yeniden')
            if self.task['leg'] in ('pickup', 'dropoff'):
                self._send_leg()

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
        return (self.task is None and not self.estop and card is not None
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

    def _set_agent_status(self, state, task_id=''):
        self.pub_agent_status.publish(String(data=agent_status_json(state, task_id)))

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
                     'distance': 0.0}
        self._publish_status(task_id, TaskStatus.WORKING, f'c_ij={bid:.4f}')
        self._set_agent_status(AgentCard.STATE_BUSY, task_id)
        if not self.estop:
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

    def _send_leg(self):
        leg = self.task['leg']
        goal = NavigateToPose.Goal()
        goal.pose = getattr(self.task['ann'], leg)
        goal.pose.header.stamp = self._now().to_msg()
        if not self.nav_client.server_is_ready():   # callback içinde bloklama yok
            self._finish_task(TaskStatus.FAILED, 'navigate_to_pose sunucusu yok')
            return
        self.get_logger().info(
            f"{self.agent_id}: {self.task['id']} -> {leg} "
            f'({goal.pose.pose.position.x:.2f}, {goal.pose.pose.position.y:.2f})')
        self.nav_handle = None
        self.nav_client.send_goal_async(goal).add_done_callback(
            lambda f, leg=leg: self._on_nav_goal(leg, f))

    def _on_nav_goal(self, leg, fut):
        handle = fut.result()
        if self.task is None or self.task['leg'] != leg:
            return
        if handle is None or not handle.accepted:
            self._finish_task(TaskStatus.FAILED, f'{leg} hedefi reddedildi')
            return
        self.nav_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, leg=leg: self._on_nav_result(leg, f))

    def _on_nav_result(self, leg, fut):
        if self.task is None or self.task['leg'] != leg:
            return
        status = fut.result().status
        self.nav_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            if leg == 'pickup':
                self.task['leg'] = 'dwell'
                self.get_logger().info(
                    f"{self.agent_id}: {self.task['id']} alındı, {self.pickup_dwell:.1f} s "
                    'yükleme')
                self.dwell_timer = self.create_timer(self.pickup_dwell, self._after_dwell)
            else:
                self._finish_task(TaskStatus.COMPLETED, 'İş Tamamlandı')
        elif status == GoalStatus.STATUS_CANCELED and self.estop:
            pass   # E-Stop serbest kalınca _on_estop bacağı yeniden gönderir
        else:
            self._finish_task(TaskStatus.FAILED, f'{leg} navigasyonu başarısız ({status})')

    def _after_dwell(self):
        self.dwell_timer.cancel()
        self.destroy_timer(self.dwell_timer)
        self.dwell_timer = None
        if self.task is None:
            return
        self.task['leg'] = 'dropoff'
        if not self.estop:
            self._send_leg()

    def _finish_task(self, status, message):
        task = self.task
        self._track_distance()
        self.task = None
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
        self._set_agent_status(AgentCard.STATE_IDLE)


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
