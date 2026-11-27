#!/usr/bin/env python3
"""
Çoklu robot Nav2 + MPPI duman (smoke) testi.

launch_sim.launch.py çalışırken iki robotun Nav2 yığınlarının AYNI ANDA
çalıştığını doğrular:
  1. Kök isim uzayında "hayalet" Nav2 düğümü yok; her robotun yığını
     /amr_X/ altında eksiksiz.
  2. TF zinciri map -> amr_X/odom -> amr_X/base_footprint her robot için mevcut.
  3. İki robota eşzamanlı NavigateToPose gönderilir; ikisi de hedefe ulaşır ve
     her biri kendi /amr_X/cmd_vel topic'inde (twist_mux çıkışı) hız yayınlar.

Kullanım:
  ros2 run rob_one nav2_multi_smoke_test.py
  ros2 run rob_one nav2_multi_smoke_test.py --ros-args -p goals:="[3.0, 1.0, 0.0, 3.0, -1.0, 0.0]"

Çıkış kodu: 0 = tüm kontroller geçti, 1 = en az bir kontrol başarısız.
"""

import math
import sys
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

NAV2_NODES = ['amcl', 'controller_server', 'planner_server', 'bt_navigator',
              'behavior_server', 'smoother_server', 'velocity_smoother',
              'waypoint_follower']


class Nav2MultiSmokeTest(Node):

    def __init__(self):
        super().__init__(
            'nav2_multi_smoke_test',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('robots', ['amr_1', 'amr_2'])
        # Robot başına [x, y, yaw] (map çerçevesi); düz liste.
        self.declare_parameter('goals', [3.0, 1.0, 0.0, 3.0, -1.0, 0.0])
        self.declare_parameter('nav_timeout', 120.0)   # sim saniyesi
        self.declare_parameter('startup_timeout', 90.0)  # duvar saati saniyesi

        self.robots = list(self.get_parameter('robots').value)
        g = list(self.get_parameter('goals').value)
        if len(g) != 3 * len(self.robots):
            raise ValueError('goals uzunluğu 3 x robot sayısı olmalı')
        self.goals = {r: g[3 * i:3 * i + 3] for i, r in enumerate(self.robots)}
        self.nav_timeout = float(self.get_parameter('nav_timeout').value)
        self.startup_timeout = float(self.get_parameter('startup_timeout').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_count = {r: 0 for r in self.robots}
        self.cmd_nonzero = {r: 0 for r in self.robots}
        self._subs = [
            self.create_subscription(Twist, f'/{r}/cmd_vel',
                                     lambda m, r=r: self._on_cmd(r, m), 10)
            for r in self.robots]
        self.clients_ = {r: ActionClient(self, NavigateToPose, f'/{r}/navigate_to_pose')
                         for r in self.robots}
        self.results = []

    # ------------------------------------------------------------------
    def _on_cmd(self, robot, msg):
        self.cmd_count[robot] += 1
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.cmd_nonzero[robot] += 1

    def _check(self, name, ok, detail=''):
        self.results.append((name, ok))
        text = f"[{'PASS' if ok else 'FAIL'}] {name}{' - ' + detail if detail else ''}"
        # rclpy, aynı satırdan farklı şiddet seviyesiyle log basılmasına izin vermez.
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        return ok

    def _spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ------------------------------------------------------------------
    def check_nodes(self):
        self._spin_for(2.0)
        names = {(ns.rstrip('/') + '/' + n) if ns != '/' else '/' + n
                 for n, ns in self.get_node_names_and_namespaces()}
        ghosts = sorted('/' + n for n in NAV2_NODES if '/' + n in names)
        self._check('Kök isim uzayında hayalet Nav2 düğümü yok', not ghosts,
                    f'bulunan: {ghosts}' if ghosts else '')
        for r in self.robots:
            missing = [n for n in NAV2_NODES if f'/{r}/{n}' not in names]
            self._check(f'{r}: Nav2 yığını eksiksiz', not missing,
                        f'eksik: {missing}' if missing else '')

    def check_tf(self):
        for r in self.robots:
            chain = [('map', f'{r}/odom'), (f'{r}/odom', f'{r}/base_footprint'),
                     ('map', f'{r}/base_footprint')]
            for parent, child in chain:
                ok = False
                end = time.monotonic() + self.startup_timeout
                while time.monotonic() < end and not ok:
                    rclpy.spin_once(self, timeout_sec=0.1)
                    ok = self.tf_buffer.can_transform(parent, child, Time())
                self._check(f'TF {parent} -> {child}', ok)

    def navigate(self):
        for r, c in self.clients_.items():
            if not c.wait_for_server(timeout_sec=self.startup_timeout):
                self._check(f'{r}: navigate_to_pose action sunucusu', False)
                return
        start_counts = dict(self.cmd_nonzero)
        handles = {}
        for r in self.robots:  # iki hedef art arda, beklemeden -> eşzamanlı
            x, y, yaw = self.goals[r]
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(x)
            goal.pose.pose.position.y = float(y)
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
            handles[r] = self.clients_[r].send_goal_async(goal)
            self.get_logger().info(f'{r}: hedef gönderildi ({x:.2f}, {y:.2f}, {yaw:.2f})')

        goal_handles = {}
        for r, fut in handles.items():
            rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
            gh = fut.result()
            if not self._check(f'{r}: hedef kabul edildi', gh is not None and gh.accepted):
                return
            goal_handles[r] = gh

        result_futs = {r: gh.get_result_async() for r, gh in goal_handles.items()}
        t0 = self.get_clock().now()
        while not all(f.done() for f in result_futs.values()):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now() - t0 > Duration(seconds=self.nav_timeout):
                break

        for r, f in result_futs.items():
            if not f.done():
                goal_handles[r].cancel_goal_async()
                self._check(f'{r}: hedefe ulaştı', False, 'zaman aşımı')
            else:
                self._check(f'{r}: hedefe ulaştı',
                            f.result().status == GoalStatus.STATUS_SUCCEEDED,
                            f'status={f.result().status}')
            moved = self.cmd_nonzero[r] - start_counts[r]
            self._check(f'{r}: /{r}/cmd_vel üzerinde sıfırdan farklı hız', moved > 0,
                        f'{moved} mesaj')

        for r in self.robots:
            try:
                t = self.tf_buffer.lookup_transform('map', f'{r}/base_footprint', Time())
                x, y, _ = self.goals[r]
                err = math.hypot(t.transform.translation.x - x,
                                 t.transform.translation.y - y)
                self._check(f'{r}: son konum hatası < 0.30 m', err < 0.30, f'{err:.3f} m')
            except Exception as e:  # noqa: BLE001
                self._check(f'{r}: son konum okunabildi', False, str(e))

    def run(self):
        self.check_nodes()
        self.check_tf()
        if all(ok for _, ok in self.results):
            self.navigate()
        passed = sum(ok for _, ok in self.results)
        self.get_logger().info(f'SONUÇ: {passed}/{len(self.results)} kontrol geçti')
        return all(ok for _, ok in self.results)


def main():
    rclpy.init()
    node = Nav2MultiSmokeTest()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
