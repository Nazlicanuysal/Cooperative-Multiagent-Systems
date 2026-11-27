"""
Agent Card yayıncısı (robot başına, /amr_X isim uzayında).

Konum  : TF map -> amr_X/base_footprint (birincil), /amr_X/amcl_pose (yedek).
Batarya: sanal model, B_i in [0, 1]; kat edilen yol ve zamanla azalır.
Durum  : /fleet/estop veya /amr_X/estop_state (stm32_bridge kilidi) -> ESTOP >
         konum yok (ERROR) > CBAA ajanının bildirdiği durum.
Çıktı  : /fleet/agent_cards (tipli alanlar + card_json).

Test için batarya çalışırken değiştirilebilir:
  ros2 param set /amr_1/agent_card_publisher battery 0.1
"""

import json
import math

from amr_msgs.msg import AgentCard, FleetEStop
from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from fleet_manager.fleet_common import (QOS_ESTOP, QOS_LATCHED, QOS_RELIABLE,
                                        TOPIC_AGENT_CARDS, TOPIC_AGENT_STATUS,
                                        TOPIC_BRIDGE_ESTOP_STATE, TOPIC_ESTOP,
                                        yaw_from_quat)


class AgentCardPublisher(Node):

    def __init__(self):
        super().__init__('agent_card_publisher')
        ns_agent = self.get_namespace().strip('/')
        self.agent_id = self.declare_parameter('agent_id', ns_agent).value or ns_agent
        if not self.agent_id:
            raise RuntimeError('agent_id boş: düğümü amr_X isim uzayında çalıştırın')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter(
            'base_frame', f'{self.agent_id}/base_footprint').value
        rate = float(self.declare_parameter('publish_rate', 2.0).value)
        self.battery = float(self.declare_parameter('initial_battery', 1.0).value)
        self.declare_parameter('battery', -1.0)   # >= 0 verilirse bataryayı ayarlar
        self.drain_per_meter = float(self.declare_parameter('drain_per_meter', 0.01).value)
        self.drain_per_second = float(self.declare_parameter('drain_per_second', 0.0002).value)
        self.pose_timeout = float(self.declare_parameter('pose_timeout', 2.0).value)
        self.add_on_set_parameters_callback(self._on_params)
        self.battery = min(max(self.battery, 0.0), 1.0)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.estop = False
        self.agent_state = AgentCard.STATE_IDLE
        self.task_id = ''
        self.mode = 'idle'
        self.priority = 0
        self.goal = None
        self.amcl = None          # (x, y, theta, Time)
        self.pose = None          # (x, y, theta)
        self.pose_source = ''
        self.last_pose_time = None
        self.last_drain_pose = None
        self.last_drain_time = None

        self.create_subscription(FleetEStop, TOPIC_ESTOP, self._on_estop, QOS_ESTOP)
        self.bridge_estop = False
        self.create_subscription(FleetEStop, TOPIC_BRIDGE_ESTOP_STATE, self._on_bridge_estop,
                                 QOS_LATCHED)
        self.create_subscription(String, TOPIC_AGENT_STATUS, self._on_status, QOS_LATCHED)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl, 10)
        self.pub = self.create_publisher(AgentCard, TOPIC_AGENT_CARDS, QOS_RELIABLE)
        self.timer = self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'{self.agent_id}: Agent Card yayını başladı (TF {self.map_frame} -> '
            f'{self.base_frame}, B_0={self.battery:.2f})')

    # --------------------------------------------------------------- girdiler
    def _on_params(self, params):
        for p in params:
            if p.name == 'battery' and p.type_ == Parameter.Type.DOUBLE and p.value >= 0.0:
                self.battery = min(max(p.value, 0.0), 1.0)
                self.get_logger().warn(f'{self.agent_id}: batarya elle {self.battery:.2f}')
        return SetParametersResult(successful=True)

    def _on_estop(self, msg):
        self.estop = msg.engaged

    def _on_bridge_estop(self, msg):
        self.bridge_estop = msg.engaged

    def _on_status(self, msg):
        try:
            d = json.loads(msg.data)
            self.agent_state = int(d.get('state', AgentCard.STATE_IDLE))
            self.task_id = str(d.get('task_id', ''))
            self.mode = str(d.get('mode', 'idle'))
            self.priority = int(d.get('priority', 0))
            self.goal = d.get('goal')
        except (ValueError, TypeError) as e:
            self.get_logger().error(f'agent_status çözülemedi: {e}')

    def _on_amcl(self, msg):
        p = msg.pose.pose
        self.amcl = (p.position.x, p.position.y, yaw_from_quat(p.orientation),
                     self.get_clock().now())

    # ----------------------------------------------------------------- döngü
    def _read_pose(self, now):
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
            tr = t.transform
            return (tr.translation.x, tr.translation.y, yaw_from_quat(tr.rotation)), 'tf'
        except TransformException:
            pass
        if self.amcl is not None and \
                now - self.amcl[3] < Duration(seconds=self.pose_timeout):
            return self.amcl[:3], 'amcl_pose'
        return None, ''

    def _update_battery(self, now):
        if self.last_drain_time is not None:
            dt = max((now - self.last_drain_time).nanoseconds * 1e-9, 0.0)
            dist = 0.0
            if self.pose is not None and self.last_drain_pose is not None:
                dist = math.hypot(self.pose[0] - self.last_drain_pose[0],
                                  self.pose[1] - self.last_drain_pose[1])
            self.battery = max(0.0, self.battery - self.drain_per_meter * dist
                               - self.drain_per_second * dt)
        self.last_drain_time = now
        self.last_drain_pose = self.pose

    def _tick(self):
        now = self.get_clock().now()
        pose, source = self._read_pose(now)
        if pose is not None:
            self.pose, self.last_pose_time = pose, now
            if source != self.pose_source:
                self.get_logger().info(f'{self.agent_id}: konum kaynağı -> {source}')
                self.pose_source = source
        pose_ok = self.last_pose_time is not None and \
            now - self.last_pose_time < Duration(seconds=self.pose_timeout)
        self._update_battery(now)

        if self.estop or self.bridge_estop:
            state = AgentCard.STATE_ESTOP
        elif not pose_ok:
            state = AgentCard.STATE_ERROR
        else:
            state = self.agent_state

        card = AgentCard()
        card.header.stamp = now.to_msg()
        card.header.frame_id = self.map_frame
        card.agent_id = self.agent_id
        if self.pose is not None:
            card.pose.x, card.pose.y, card.pose.theta = self.pose
        card.battery = float(self.battery)
        card.state = state
        card.current_task_id = self.task_id
        card.card_json = json.dumps({
            'agent_id': self.agent_id,
            'stamp': now.nanoseconds * 1e-9,
            'pose': {'x': card.pose.x, 'y': card.pose.y, 'theta': card.pose.theta,
                     'frame': self.map_frame, 'source': self.pose_source},
            'battery': round(card.battery, 4),
            'state': state,
            'current_task_id': self.task_id,
            'mode': 'estop' if (self.estop or self.bridge_estop) else self.mode,
            'priority': self.priority,
            'goal': self.goal,
        })
        self.pub.publish(card)


def main(args=None):
    rclpy.init(args=args)
    node = AgentCardPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
