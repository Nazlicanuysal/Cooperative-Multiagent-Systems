"""
stm32_bridge canlı güvenlik testi (Gazebo; launch_sim + fleet.launch çalışırken).

  ros2 run stm32_bridge bridge_safety_test [--ros-args -p db_path:=...]

1. Yerel E-Stop: amr_1 hedefe giderken /amr_1/e_stop=true -> /amr_1/cmd_vel anında
   sıfır, robot durur (odom), twist_mux kilidi cmd_vel_mux'ı keser, kaynak aktifken
   reset reddedilir, e_stop=false sonrası kilit sürer (manual), reset -> yeniden hareket.
2. Global E-Stop: /fleet/set_estop=true -> aynı kontroller, set_estop=false + reset.
3. Watchdog: /amr_1/cmd_vel_mux'a doğrudan komut, sonra kesinti -> ~cmd_watchdog_timeout
   içinde sıfır. Ayrıca hız kırpma (wz=5 -> 1.9) ve NaN -> sıfır.
4. SQLite motor_runtime: yalnızca bu koşuda eklenen satırlar (önceki oturumlardan
   bağımsız): aktif süre >= 1 s artmış ve azalmamış, estop_count >= 2 artmış,
   local + fleet kilitleri kaydedilmiş.
Çıkış kodu 0 = tüm kontroller geçti.
"""

import math
import os
import sqlite3
import sys
import time

from amr_msgs.msg import FleetEStop
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
ZERO = 1e-6


class BridgeSafetyTest(Node):

    def __init__(self):
        super().__init__('bridge_safety_test', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        p = self.declare_parameter
        self.r = p('robot', 'amr_1').value
        # Global E-Stop tüm köprüleri kilitler (manual politika): test sonunda onlar da
        # sıfırlanır ki sonraki testler kilitli robotla başlamasın.
        self.others = list(p('other_robots', ['amr_2']).value)
        self.db_path = os.path.expanduser(p('db_path', '~/.ros/amr_fleet.db').value)
        # İki uzun hedef arasında gidip gelinir (harita: deneme_world, koridor y=1.5)
        self.goals = [tuple(p('goal_a', [6.5, 1.5, 0.0]).value),
                      tuple(p('goal_b', [0.5, 1.5, math.pi]).value)]
        self.goal_idx = 0
        self.watchdog_timeout = float(p('cmd_watchdog_timeout', 0.5).value)
        r = self.r
        self.out = []          # (t, vx, wz) /amr_X/cmd_vel
        self.mux = []          # (t,) /amr_X/cmd_vel_mux
        self.speed = 0.0
        self.estop_state = None
        self.create_subscription(Twist, f'/{r}/cmd_vel', self._on_out, 50)
        self.create_subscription(Twist, f'/{r}/cmd_vel_mux',
                                 lambda m: self.mux.append(self._t()), 50)
        self.create_subscription(Odometry, f'/{r}/odom', self._on_odom, 10)
        self.create_subscription(FleetEStop, f'/{r}/estop_state',
                                 lambda m: setattr(self, 'estop_state', m), LATCHED)
        self.pub_estop = self.create_publisher(Bool, f'/{r}/e_stop', 10)
        self.pub_mux = self.create_publisher(Twist, f'/{r}/cmd_vel_mux', 10)
        self.reset_cli = self.create_client(Trigger, f'/{r}/reset_estop')
        self.fleet_cli = self.create_client(SetBool, '/fleet/set_estop')
        self.nav = ActionClient(self, NavigateToPose, f'/{r}/navigate_to_pose')
        self.goal_handle = None
        self.db_start = (0, 0, 0.0)
        self.results = []

    # ------------------------------------------------------------ yardımcı
    def _t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_out(self, m):
        self.out.append((self._t(), m.linear.x, m.angular.z))

    def _on_odom(self, m):
        self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.angular.z * 0.3)

    def _check(self, name, ok, detail=''):
        self.results.append(bool(ok))
        text = f"[{'PASS' if ok else 'FAIL'}] {name}{' - ' + detail if detail else ''}"
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        return ok

    def _spin(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def _until(self, cond, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if cond():
                return True
        return False

    def _wait(self, fut, sec=10.0):
        self._until(fut.done, sec)
        return fut.result() if fut.done() else None

    def _call(self, cli, req):
        if not cli.wait_for_service(timeout_sec=5.0):
            return None
        return self._wait(cli.call_async(req))

    def _set_fleet(self, on):
        req = SetBool.Request()
        req.data = on
        return self._call(self.fleet_cli, req)

    def _release_fleet(self):
        self._set_fleet(False)
        self._spin(0.5)
        for r in self.others:
            cli = self.create_client(Trigger, f'/{r}/reset_estop')
            res = self._call(cli, Trigger.Request())
            self._check(f'Global E-Stop: {r} köprüsü de kilitlenmişti, reset',
                        res is not None and res.success, res.message if res else 'yanıt yok')

    def _reset(self):
        return self._call(self.reset_cli, Trigger.Request())

    def _local(self, on):
        for _ in range(3):                         # güvenilir teslim için birkaç kez
            self.pub_estop.publish(Bool(data=on))
            self._spin(0.05)

    def _go(self):
        """Sıradaki uzun hedefe git; robotun hareket etmeye başladığını bekle."""
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        x, y, yaw = self.goals[self.goal_idx % 2]
        self.goal_idx += 1
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z = math.sin(yaw / 2)
        g.pose.pose.orientation.w = math.cos(yaw / 2)
        h = self._wait(self.nav.send_goal_async(g))
        self.goal_handle = h if h is not None and h.accepted else None
        return self.goal_handle is not None and self._until(lambda: self.speed > 0.15, 25.0)

    def _out_since(self, t0):
        return [o for o in self.out if o[0] >= t0]

    def _estop_cycle(self, label, engage, release):
        """Hareket halindeyken E-Stop -> sıfır, durma, kilit, reset -> yeniden hareket."""
        moving = self._go()
        if not self._check(f'{label}: robot hareket halinde', moving,
                           f'hız={self.speed:.2f}'):
            return
        t0 = self._t()
        engage()
        first_zero = self._until(lambda: any(abs(vx) < ZERO and abs(wz) < ZERO
                                             for _, vx, wz in self._out_since(t0)), 2.0)
        zs = [o for o in self._out_since(t0) if abs(o[1]) < ZERO and abs(o[2]) < ZERO]
        lat = (zs[0][0] - t0) if zs else math.inf
        # Sıfır komut E-Stop callback'inde anında yayınlanır; ölçüm sim saatiyle yapılır ve
        # Gazebo /clock ~10 Hz (100 ms adım) olduğundan tam bir adıma denk gelebilir.
        self._check(f'{label}: /{self.r}/cmd_vel sıfırlandı', first_zero and lat <= 0.15,
                    f'gecikme={lat * 1000:.0f} ms (sim saati, 100 ms çözünürlük)')
        stopped = self._until(lambda: self.speed < 0.02, 5.0)
        self._check(f'{label}: robot durdu (odom)', stopped, f'hız={self.speed:.3f}')
        t1 = self._t()
        self._spin(2.0)
        nonzero = [o for o in self._out_since(t1) if abs(o[1]) > ZERO or abs(o[2]) > ZERO]
        mux = [t for t in self.mux if t >= t1]
        latched = self.estop_state is not None and self.estop_state.engaged
        self._check(f'{label}: kilitli, çıkış sürekli sıfır (2 s)',
                    latched and not nonzero and len(self._out_since(t1)) > 50,
                    f'sıfır dışı={len(nonzero)}, yayın={len(self._out_since(t1))}, '
                    f'estop_state={self.estop_state.reason if self.estop_state else None}')
        self._check(f'{label}: twist_mux kilidi cmd_vel_mux\'ı kesti', len(mux) == 0,
                    f'cmd_vel_mux mesajı={len(mux)}')
        res = self._reset()
        self._check(f'{label}: kaynak aktifken reset reddedildi',
                    res is not None and not res.success, res.message if res else 'yanıt yok')
        release()
        t2 = self._t()
        self._spin(2.0)
        nonzero = [o for o in self._out_since(t2) if abs(o[1]) > ZERO or abs(o[2]) > ZERO]
        self._check(f'{label}: kaynak bırakıldı ama kilit sürüyor (manual politika)',
                    not nonzero and self.estop_state.engaged, f'sıfır dışı={len(nonzero)}')
        res = self._reset()
        self._check(f'{label}: reset_estop kabul', res is not None and res.success,
                    res.message if res else 'yanıt yok')
        self._until(lambda: self.estop_state is not None and not self.estop_state.engaged,
                    3.0)
        moving = self._go()
        self._check(f'{label}: reset sonrası yeniden hareket', moving,
                    f'hız={self.speed:.2f}')

    def _watchdog(self):
        if self.goal_handle is not None:
            self._wait(self.goal_handle.cancel_goal_async(), 5.0)
            self.goal_handle = None
        self._until(lambda: self.speed < 0.02, 6.0)
        self._spin(2.0)                            # Nav2 / smoother sussun
        cmd = Twist()
        cmd.angular.z = 0.5                        # yerinde dönüş: öteleme yok
        for _ in range(30):                        # 1.5 s @ 20 Hz
            self.pub_mux.publish(cmd)
            self._spin(0.05)
        live = self.out[-1] if self.out else (0, 0, 0)
        self._check('Watchdog: komut akarken çıkış geçiyor', abs(live[2] - 0.5) < 1e-6,
                    f'wz={live[2]:.2f}')
        t0 = self._t()
        ok = self._until(lambda: any(abs(o[2]) < ZERO for o in self._out_since(t0)), 3.0)
        zs = [o for o in self._out_since(t0) if abs(o[2]) < ZERO]
        dt = zs[0][0] - t0 if zs else math.inf
        self._check('Watchdog: komut kesilince sıfır hız',
                    ok and self.watchdog_timeout - 0.1 <= dt <= self.watchdog_timeout + 0.15,
                    f'kesintiden sonra {dt:.2f} s (timeout {self.watchdog_timeout} s)')
        cmd.angular.z = 5.0
        for _ in range(4):
            self.pub_mux.publish(cmd)
            self._spin(0.05)
        self._check('Kırpma: wz=5.0 -> 1.9', abs(self.out[-1][2] - 1.9) < 1e-6,
                    f'wz={self.out[-1][2]:.2f}')
        cmd.angular.z = 0.0
        cmd.linear.x = float('nan')
        t0 = self._t()
        for _ in range(4):
            self.pub_mux.publish(cmd)
            self._spin(0.05)
        after = self._out_since(t0 + 0.05)
        self._check('NaN komut -> sıfır', after and all(abs(o[1]) < ZERO for o in after),
                    f'{len(after)} çıkış')
        self._until(lambda: self.speed < 0.02, 5.0)

    def _db_baseline(self):
        """
        Record this robot's last motor_runtime row before the test starts.

        Test yalnızca bu koşuda eklenen satırları değerlendirir (idempotent): önceki
        simülasyon oturumlarının satırları active_time_s / estop_count'u 0'dan yeniden
        başlattığı için karışırsa yanlış negatif verir.
        Döndürür: (son id, estop_count, uptime_s); tablo/satır yoksa (0, 0, 0.0).
        """
        try:
            con = sqlite3.connect(self.db_path)
            row = con.execute(
                'SELECT id, estop_count, uptime_s FROM motor_runtime WHERE agent_id = ? '
                'ORDER BY id DESC LIMIT 1', (self.r,)).fetchone()
            con.close()
        except sqlite3.Error:
            row = None                          # tablo henüz yok: Dispatcher oluşturacak
        return (row[0], row[1] or 0, row[2] or 0.0) if row else (0, 0, 0.0)

    def _db(self):
        self._spin(7.0)                            # runtime_log_period (5 s)
        start_id, start_count, start_uptime = self.db_start
        try:
            con = sqlite3.connect(self.db_path)
            rows = con.execute(
                'SELECT active_time_s, uptime_s, estop_count, estop_latched, estop_sources '
                'FROM motor_runtime WHERE agent_id = ? AND id > ? ORDER BY id',
                (self.r, start_id)).fetchall()
            con.close()
        except sqlite3.Error as e:
            self._check('SQLite motor_runtime okunabildi', False, str(e))
            return
        self._check('SQLite motor_runtime satırları (bu koşu)', len(rows) >= 3,
                    f'{len(rows)} yeni satır (id > {start_id})')
        if not rows:
            return
        act = [r[0] for r in rows]
        self._check('motor_runtime: aktif sürüş süresi bu koşuda birikti ve azalmıyor',
                    act[-1] - act[0] >= 1.0 and all(b >= a for a, b in zip(act, act[1:])),
                    f'ilk={act[0]:.1f} s son={act[-1]:.1f} s (+{act[-1] - act[0]:.1f} s), '
                    f'uptime={rows[-1][1]:.0f} s')
        # Köprü başlangıç satırından beri yeniden başlamadıysa (uptime azalmadı) sayaç
        # o satırın estop_count'undan devam eder; yeniden başladıysa 0'dan.
        base = start_count if start_id and rows[0][1] >= start_uptime else 0
        delta = rows[-1][2] - base
        latched = [r for r in rows if r[3]]
        sources = {src for r in latched for src in r[4].split(',') if src}
        self._check('motor_runtime: bu koşunun E-Stop kilitleri kaydedildi',
                    delta >= 2 and latched and {'local', 'fleet'} <= sources,
                    f'estop_count +{delta} ({base} -> {rows[-1][2]}), kilitli satır='
                    f'{len(latched)}, kaynaklar={sorted(sources)}')

    def run(self):
        ok = self.nav.wait_for_server(timeout_sec=30.0) and \
            self.reset_cli.wait_for_service(timeout_sec=10.0)
        if not self._check('navigate_to_pose + reset_estop hazır', ok):
            return False
        self._until(lambda: self.get_clock().now().nanoseconds > 0, 10.0)
        self.db_start = self._db_baseline()
        self._local(False)
        self._set_fleet(False)
        self._reset()
        self._estop_cycle('Yerel E-Stop', lambda: self._local(True), lambda: self._local(False))
        self._estop_cycle('Global E-Stop', lambda: self._set_fleet(True),
                          lambda: self._release_fleet())
        self._watchdog()
        self._db()
        return all(self.results)


def main():
    rclpy.init()
    node = BridgeSafetyTest()
    ok = False
    try:
        ok = node.run()
    finally:
        if node.goal_handle is not None:
            node.goal_handle.cancel_goal_async()
            node._spin(0.5)
        node.get_logger().info(f'SONUÇ: {sum(node.results)}/{len(node.results)} kontrol geçti')
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
