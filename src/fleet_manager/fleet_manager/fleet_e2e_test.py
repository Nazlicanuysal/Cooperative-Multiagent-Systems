"""
Filo uçtan uca testi: SubmitTask -> CBAA -> pickup -> dropoff -> SQL.

launch_sim.launch.py ve fleet.launch.py çalışırken:
  ros2 run fleet_manager fleet_e2e_test
  ros2 run fleet_manager fleet_e2e_test --ros-args -p tasks:="[3.0,-1.0,0.0, 5.0,-1.0,0.0]"

tasks: görev başına [px, py, pyaw, dx, dy, dyaw] (map çerçevesi), düz liste.

Kontroller:
  * Her görev tam olarak bir ajan tarafından WORKING yapıldı (çakışma yok).
  * Aynı ajan görevi COMPLETED yaptı; kazanan, CBAA ile tutarlı (en yüksek y_ij).
  * Yayınlanan c_ij değerleri c_ij = w1*exp(-alpha*d_ij) + w2*B_i ile uyumlu.
  * SQLite'ta görev COMPLETED, ajan ve mesafe kayıtlı.
Çıkış kodu 0 = tüm kontroller geçti.
"""

import math
import os
import sys
import time

from amr_msgs.msg import AgentCard, CbaaBid, TaskStatus
from amr_msgs.srv import SubmitTask
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from fleet_manager.cbaa_core import local_bid
from fleet_manager.fleet_common import (QOS_RELIABLE, quat_from_yaw, SRV_SUBMIT_TASK,
                                        TOPIC_AGENT_CARDS, TOPIC_CBAA_BIDS,
                                        TOPIC_TASK_STATUS)
from fleet_manager.fleet_db import FleetDatabase


class FleetE2ETest(Node):

    def __init__(self):
        super().__init__('fleet_e2e_test', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        p = self.declare_parameter
        self.robots = list(p('robots', ['amr_1', 'amr_2']).value)
        flat = list(p('tasks', [3.0, -1.0, 0.0, 5.0, -1.0, 0.0]).value)
        if len(flat) % 6:
            raise ValueError('tasks uzunluğu 6nın katı olmalı')
        self.task_specs = [flat[i:i + 6] for i in range(0, len(flat), 6)]
        self.timeout = float(p('timeout', 300.0).value)        # sim saniyesi
        self.db_path = p('db_path', '~/.ros/amr_fleet.db').value
        self.w1 = float(p('w1', 0.7).value)
        self.w2 = float(p('w2', 0.3).value)
        self.alpha = float(p('alpha', 0.2).value)

        self.cards = {}
        self.statuses = []                  # (task_id, agent_id, status)
        self.bid_samples = {}               # (agent, task) -> (c, d, B)
        self.final_y = {}                   # task -> (y, z) WORKING öncesi son uzlaşma
        self.create_subscription(AgentCard, TOPIC_AGENT_CARDS, self._on_card, QOS_RELIABLE)
        self.create_subscription(TaskStatus, TOPIC_TASK_STATUS, self._on_status,
                                 QOS_RELIABLE)
        self.create_subscription(CbaaBid, TOPIC_CBAA_BIDS, self._on_bid, QOS_RELIABLE)
        self.submit = self.create_client(SubmitTask, SRV_SUBMIT_TASK)
        self.results = []

    # ------------------------------------------------------------------ girdi
    def _on_card(self, msg):
        self.cards[msg.agent_id] = msg

    def _on_status(self, msg):
        self.statuses.append((msg.task_id, msg.agent_id, msg.status))

    def _on_bid(self, msg):
        card = self.cards.get(msg.agent_id)
        working = {t for t, _, st in self.statuses if st == TaskStatus.WORKING}
        for j, y, z, c, d in zip(msg.task_ids, msg.winning_bids, msg.winning_agents,
                                 msg.own_bids, msg.path_lengths):
            key = (msg.agent_id, j)
            # Son anlamlı yerel teklif (c_ij > 0) ya da hiç teklif yoksa ilk örnek
            if card is not None and (c > 0.0 or key not in self.bid_samples):
                self.bid_samples[key] = (c, d, card.battery)
            if j not in working:
                self.final_y[j] = (y, z)

    # --------------------------------------------------------------- yardımcı
    def _check(self, name, ok, detail=''):
        self.results.append(ok)
        text = f"[{'PASS' if ok else 'FAIL'}] {name}{' - ' + detail if detail else ''}"
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        return ok

    def _spin_until(self, cond, wall_timeout):
        end = time.monotonic() + wall_timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if cond():
                return True
        return False

    # ------------------------------------------------------------------ akış
    def run(self):
        ok = self._spin_until(lambda: all(r in self.cards for r in self.robots), 60.0)
        if not self._check('Tüm ajanların Agent Card yayını', ok, str(sorted(self.cards))):
            return False
        for r in self.robots:
            c = self.cards[r]
            self.get_logger().info(
                f'{r}: ({c.pose.x:.2f}, {c.pose.y:.2f}) B_i={c.battery:.3f} state={c.state}')
        if not self._check('SubmitTask servisi', self.submit.wait_for_service(10.0)):
            return False

        task_ids = []
        for spec in self.task_specs:
            req = SubmitTask.Request()
            for pose, (x, y, yaw) in ((req.pickup, spec[0:3]), (req.dropoff, spec[3:6])):
                pose.header.frame_id = 'map'
                pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
                 pose.pose.orientation.w) = quat_from_yaw(float(yaw))
            req.description = f'e2e ({spec[0]:.1f},{spec[1]:.1f})->({spec[3]:.1f},{spec[4]:.1f})'
            fut = self.submit.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
            res = fut.result()
            if not self._check(f'Görev kabul edildi {req.description}',
                               res is not None and res.accepted,
                               res.task_id if res else 'yanıt yok'):
                return False
            task_ids.append(res.task_id)

        def all_final():
            done = {t for t, _, s in self.statuses
                    if s in (TaskStatus.COMPLETED, TaskStatus.FAILED, TaskStatus.CANCELED)}
            return all(t in done for t in task_ids)

        self._spin_until(lambda: self.get_clock().now().nanoseconds > 0, 10.0)  # /clock
        t0 = self.get_clock().now()
        while not all_final():
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.get_clock().now() - t0).nanoseconds * 1e-9 > self.timeout:
                break
        self._spin_until(lambda: False, 2.0)   # ReportTaskResult DB'ye yazılsın

        self._verify(task_ids)
        return all(self.results)

    def _verify(self, task_ids):
        db = FleetDatabase(os.path.expanduser(self.db_path))
        executors = {}
        for j in task_ids:
            working = sorted({a for t, a, s in self.statuses
                              if t == j and s == TaskStatus.WORKING})
            completed = sorted({a for t, a, s in self.statuses
                                if t == j and s == TaskStatus.COMPLETED})
            self._check(f'{j}: tek ajan WORKING (çakışma yok)', len(working) == 1,
                        str(working))
            self._check(f'{j}: COMPLETED', completed == working and len(completed) == 1,
                        f'WORKING={working} COMPLETED={completed}')
            if working:
                executors.setdefault(working[0], []).append(j)
            y, z = self.final_y.get(j, (0.0, ''))
            self._check(f'{j}: kazanan uzlaşılan z_ij ile aynı', working == [z],
                        f'z_ij={z} y_ij={y:.4f}')
            bids = {a: v for (a, t), v in self.bid_samples.items() if t == j}
            for a, (c, d, b) in sorted(bids.items()):
                exp = local_bid(d, b, self.w1, self.w2, self.alpha)
                # B_i yayın anları arasında biraz düşebilir -> 1e-3 tolerans
                self._check(f'{j}: {a} c_ij formülle uyumlu',
                            math.isclose(c, exp, abs_tol=1e-3),
                            f'c={c:.4f} beklenen={exp:.4f} (d={d:.2f} m, B={b:.3f})')
            if bids:
                self.get_logger().info(f'{j}: teklifler ' + ', '.join(
                    f'{a}: c={v[0]:.4f} (d={v[1]:.2f} m, B={v[2]:.3f})'
                    for a, v in sorted(bids.items())))
            if len(task_ids) == 1 and bids and working:
                # Tek görevde CBAA kazananı = en yüksek c_ij (eşitlikte küçük agent_id)
                best = sorted(bids.items(), key=lambda kv: (-kv[1][0], kv[0]))[0][0]
                self._check(f'{j}: kazanan en yüksek c_ij sahibi', working == [best],
                            f'en yüksek={best}')
            row = db.get_task(j)
            self._check(f'{j}: SQLite kaydı COMPLETED',
                        row is not None and row['status'] == 'COMPLETED'
                        and row['agent_id'] == (working[0] if working else None)
                        and (row['distance_m'] or 0) > 0.5,
                        f"status={row and row['status']} agent={row and row['agent_id']} "
                        f"mesafe={row and row['distance_m']} m süre={row and row['duration_s']} s")
        for a, js in executors.items():
            self.get_logger().info(f'{a} -> {js}')
        db.close()


def main():
    rclpy.init()
    node = FleetE2ETest()
    try:
        ok = node.run()
    finally:
        node.get_logger().info(f'SONUÇ: {sum(node.results)}/{len(node.results)} kontrol geçti')
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
