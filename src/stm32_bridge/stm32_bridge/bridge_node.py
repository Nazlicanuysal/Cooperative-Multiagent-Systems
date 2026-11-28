"""
stm32_bridge düğümü (robot başına, /amr_X/stm32_bridge).

Hız zinciri:
  velocity_smoother -> twist_mux -> /amr_X/cmd_vel_mux -> [stm32_bridge] -> /amr_X/cmd_vel
  simülasyon: /amr_X/cmd_vel'i Gazebo diff_drive eklentisi dinler
  donanım   : /amr_X/cmd_vel'i STM32 üzerindeki micro-ROS düğümü dinler (README)

Güvenlik (bridge_core.SafetyCore):
  * Kilitli E-Stop: /amr_X/e_stop (std_msgs/Bool), /fleet/estop (amr_msgs/FleetEStop,
    RELIABLE + TRANSIENT_LOCAL), donanımda MCU kalp atışı kesilmesi.
    Serbest bırakma: /amr_X/reset_estop (std_srvs/Trigger), reset_policy parametresi.
  * Komut watchdog'u: cmd_watchdog_timeout içinde komut yoksa sıfır çıkış.
  * Hız kırpma + NaN/inf reddi; çıkış output_rate Hz'de sürekli yayınlanır
    (Gazebo diff_drive'ın kendi zaman aşımı yoktur; sıfır da sürekli gönderilir).
Durum yayınları:
  /amr_X/estop_lock  (std_msgs/Bool, latched)   -> twist_mux 'locks' (öncelik 255)
  /amr_X/estop_state (amr_msgs/FleetEStop, latched) -> Agent Card / CBAA ajanı
  /fleet/motor_runtime (amr_msgs/MotorRuntime)  -> Dispatcher -> SQLite motor_runtime

Profil: hardware_mode (bool) -> parametreler '<sim|hardware>.<ad>' altından okunur.
"""

from amr_msgs.msg import FleetEStop, MotorRuntime
from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, qos_profile_sensor_data,
                       ReliabilityPolicy)
from std_msgs.msg import Bool, UInt32
from std_srvs.srv import Trigger

from stm32_bridge.bridge_core import SafetyCore

QOS_LATCHED = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_RELIABLE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)

PROFILE_DEFAULTS = {
    #                         sim     hardware
    'cmd_watchdog_timeout': (0.5, 0.25),     # [s]
    'require_mcu_heartbeat': (False, True),
    'mcu_heartbeat_timeout': (0.3, 0.3),     # [s] STM32 >= 10 Hz kalp atışı
}


class Stm32Bridge(Node):

    def __init__(self):
        super().__init__('stm32_bridge')
        ns_agent = self.get_namespace().strip('/')
        p = self.declare_parameter
        self.agent_id = p('agent_id', ns_agent).value or ns_agent
        self.hardware_mode = bool(p('hardware_mode', False).value)
        profile = 'hardware' if self.hardware_mode else 'sim'
        prof = {}
        for name, (sim_v, hw_v) in PROFILE_DEFAULTS.items():
            p(f'sim.{name}', sim_v)
            p(f'hardware.{name}', hw_v)
            prof[name] = self.get_parameter(f'{profile}.{name}').value
        self.output_rate = float(p('output_rate', 50.0).value)
        self.runtime_period = float(p('runtime_publish_period', 1.0).value)
        self.core = SafetyCore(
            cmd_timeout=float(prof['cmd_watchdog_timeout']),
            max_vx=float(p('max_vx', 0.65).value),
            min_vx=float(p('min_vx', -0.15).value),
            max_wz=float(p('max_wz', 1.9).value),
            require_heartbeat=bool(prof['require_mcu_heartbeat']),
            heartbeat_timeout=float(prof['mcu_heartbeat_timeout']),
            reset_policy=p('reset_policy', 'manual').value)

        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_lock = self.create_publisher(Bool, 'estop_lock', QOS_LATCHED)
        self.pub_state = self.create_publisher(FleetEStop, 'estop_state', QOS_LATCHED)
        self.pub_runtime = self.create_publisher(MotorRuntime, '/fleet/motor_runtime',
                                                 QOS_RELIABLE)
        self.create_subscription(Twist, 'cmd_vel_mux', self._on_cmd, QOS_RELIABLE)
        self.create_subscription(Bool, 'e_stop', self._on_local_estop, QOS_RELIABLE)
        self.create_subscription(FleetEStop, '/fleet/estop', self._on_fleet_estop,
                                 QOS_LATCHED)
        self.create_subscription(UInt32, 'mcu_heartbeat', self._on_heartbeat,
                                 qos_profile_sensor_data)
        self.create_service(Trigger, 'reset_estop', self._on_reset)
        # Çıkış zamanlayıcısı monoton (steady) saatle: Gazebo /clock'u ~10 Hz yayınladığından
        # sim-zamanlı bir zamanlayıcı 50 Hz'i tutturamaz (~19 Hz ölçüldü). Watchdog ve E-Stop
        # kararları yine düğüm saatiyle (sim zamanı) verilir.
        self.create_timer(1.0 / self.output_rate, self._tick,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(self.runtime_period, self._publish_runtime)
        self._prev_reason = None
        self._publish_state()
        self.get_logger().info(
            f'{self.agent_id}: stm32_bridge hazır (profil={profile}, '
            f'watchdog={self.core.cmd_timeout}s, heartbeat='
            f"{'zorunlu' if self.core.require_heartbeat else 'kapalı'}, "
            f'sınırlar vx=[{self.core.min_vx}, {self.core.max_vx}] wz=±{self.core.max_wz}, '
            f'reset={self.core.reset_policy})')

    def _t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---------------------------------------------------------------- girdiler
    def _on_cmd(self, msg):
        if not self.core.command(self._t(), msg.linear.x, msg.angular.z):
            self.get_logger().warn(f'{self.agent_id}: NaN/inf komut reddedildi -> sıfır')

    def _set_source(self, source, active, reason=''):
        before = (self.core.latched, tuple(self.core.active_sources()))
        entered = self.core.set_source(source, active)
        if entered:
            self.get_logger().error(f'{self.agent_id}: E-STOP KİLİTLENDİ ({source}) {reason}')
            self._publish_twist(0.0, 0.0)           # zamanlayıcıyı beklemeden dur
        self._publish_state()
        if (self.core.latched, tuple(self.core.active_sources())) != before:
            self._publish_runtime()                 # güvenlik olayı 1 Hz'i beklemesin

    def _on_local_estop(self, msg):
        self._set_source('local', msg.data)

    def _on_fleet_estop(self, msg):
        self._set_source('fleet', msg.engaged, msg.reason)

    def _on_heartbeat(self, _msg):
        self.core.heartbeat(self._t())

    def _on_reset(self, _req, res):
        res.success, res.message = self.core.reset()
        # rclpy aynı satırdan farklı seviyede log basmaya izin vermez -> ayrı çağrılar
        if res.success:
            self.get_logger().info(f'{self.agent_id}: reset_estop -> {res.message}')
        else:
            self.get_logger().warn(f'{self.agent_id}: reset_estop -> {res.message}')
        self._publish_state()
        self._publish_runtime()                     # kilit açılışı da anında kayda geçsin
        return res

    # ------------------------------------------------------------------- çıkış
    def _publish_twist(self, vx, wz):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(vx), float(wz)
        self.pub_cmd.publish(msg)

    def _publish_state(self):
        latched = self.core.latched
        self.pub_lock.publish(Bool(data=latched))
        st = FleetEStop()
        st.header.stamp = self.get_clock().now().to_msg()
        st.engaged = latched
        st.source = f'{self.agent_id}/stm32_bridge'
        st.reason = ','.join(self.core.active_sources()) or ('latched' if latched else '')
        self.pub_state.publish(st)

    def _tick(self):
        t = self._t()
        was_latched = self.core.latched
        vx, wz, reason = self.core.output(t)
        self._publish_twist(vx, wz)
        if self.core.latched != was_latched:      # ör. kalp atışı kaybı
            if self.core.latched:
                self.get_logger().error(
                    f'{self.agent_id}: E-STOP KİLİTLENDİ ({self.core.active_sources()})')
            self._publish_state()
            self._publish_runtime()
        if reason != self._prev_reason:
            if reason == 'watchdog' and self._prev_reason == 'ok':
                self.get_logger().warn(
                    f'{self.agent_id}: komut watchdog ({self.core.cmd_timeout}s) -> sıfır hız')
            self._prev_reason = reason

    def _publish_runtime(self):
        t = self._t()
        m = MotorRuntime()
        m.header.stamp = self.get_clock().now().to_msg()
        m.agent_id = self.agent_id
        m.hardware_mode = self.hardware_mode
        m.active_time_s = float(self.core.active_time)
        m.uptime_s = float(self.core.uptime(t))
        m.estop_count = int(self.core.estop_count)
        m.estop_latched = self.core.latched
        m.estop_sources = self.core.active_sources()
        m.cmd_watchdog_active = self.core.last_reason == 'watchdog'
        m.mcu_ok = self.core.mcu_ok(t)
        m.cmd_vx, m.cmd_wz = (float(v) for v in self.core.last_output)
        self.pub_runtime.publish(m)
        self._publish_state()                     # latched durumun periyodik tazelenmesi


def main(args=None):
    rclpy.init(args=args)
    node = Stm32Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
