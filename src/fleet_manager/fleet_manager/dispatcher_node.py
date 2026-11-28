"""
Merkezi Pano (Dispatcher): SQLite hafızası + görev ilanı + Global E-Stop.

Merkez görevi ATAMAZ; yalnızca ilan eder. Atamayı ajanlar CBAA ile yapar.

  /fleet/submit_task          (amr_msgs/srv/SubmitTask)      -> DB'ye ekle + ilan et
  /fleet/report_task_result   (amr_msgs/srv/ReportTaskResult) -> sonucu DB'ye yaz
  /fleet/set_estop            (std_srvs/srv/SetBool)          -> Global E-Stop
  /fleet/deadlock_override    (amr_msgs/srv/DeadlockOverride) -> /amr_X/deadlock_command
  /fleet/task_announcements   (RELIABLE)                      <- açık görevler
  /fleet/estop                (RELIABLE + TRANSIENT_LOCAL)
  /fleet/task_status, /fleet/agent_cards, /fleet/deadlock_events -> DB log
  /fleet/motor_runtime (stm32_bridge)                         -> DB motor_runtime

DB'ye doğrudan (ör. sqlite3 ile) SUBMITTED eklenen görevler de db_poll_period
aralıkla bulunup ilan edilir. Açık görevler reannounce_period aralıkla yeniden
ilan edilir (geç katılan ajanlar kaçırmasın).
"""

from amr_msgs.msg import (AgentCard, DeadlockEvent, FleetEStop, MotorRuntime,
                          TaskAnnouncement, TaskStatus)
from amr_msgs.srv import DeadlockOverride, ReportTaskResult, SubmitTask
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool

from fleet_manager.fleet_common import (ACTION_NAMES, QOS_ESTOP, QOS_RELIABLE,
                                        quat_from_yaw, SRV_DEADLOCK_COMMAND,
                                        SRV_DEADLOCK_OVERRIDE, SRV_REPORT_RESULT,
                                        SRV_SET_ESTOP, SRV_SUBMIT_TASK, TOPIC_AGENT_CARDS,
                                        TOPIC_DEADLOCK_EVENTS, TOPIC_ESTOP,
                                        TOPIC_MOTOR_RUNTIME,
                                        TOPIC_TASK_ANNOUNCEMENTS, TOPIC_TASK_STATUS,
                                        yaw_from_quat)
from fleet_manager.fleet_db import FleetDatabase, TASK_STATUS_NAMES


class Dispatcher(Node):

    def __init__(self):
        super().__init__('dispatcher')
        db_path = self.declare_parameter('db_path', '~/.ros/amr_fleet.db').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        reannounce = float(self.declare_parameter('reannounce_period', 5.0).value)
        poll = float(self.declare_parameter('db_poll_period', 2.0).value)
        self.agent_log_period = float(self.declare_parameter('agent_log_period', 5.0).value)
        self.runtime_log_period = float(
            self.declare_parameter('runtime_log_period', 5.0).value)
        self.last_runtime_log = {}

        self.db = FleetDatabase(db_path)
        self.get_logger().info(f'SQLite veri tabanı: {self.db.path}')
        self.last_agent_log = {}

        self.pub_announce = self.create_publisher(
            TaskAnnouncement, TOPIC_TASK_ANNOUNCEMENTS, QOS_RELIABLE)
        self.pub_estop = self.create_publisher(FleetEStop, TOPIC_ESTOP, QOS_ESTOP)
        self.create_subscription(TaskStatus, TOPIC_TASK_STATUS, self._on_status,
                                 QOS_RELIABLE)
        self.create_subscription(AgentCard, TOPIC_AGENT_CARDS, self._on_card, QOS_RELIABLE)
        self.create_service(SubmitTask, SRV_SUBMIT_TASK, self._on_submit)
        self.create_service(ReportTaskResult, SRV_REPORT_RESULT, self._on_report)
        self.create_service(SetBool, SRV_SET_ESTOP, self._on_set_estop)
        self.create_service(DeadlockOverride, SRV_DEADLOCK_OVERRIDE, self._on_override)
        self.create_subscription(DeadlockEvent, TOPIC_DEADLOCK_EVENTS, self._on_deadlock_event,
                                 QOS_RELIABLE)
        self.command_clients = {}
        self.create_subscription(MotorRuntime, TOPIC_MOTOR_RUNTIME, self._on_runtime,
                                 QOS_RELIABLE)
        self.create_timer(poll, self._poll_db)
        self.create_timer(reannounce, self._reannounce)
        self._publish_estop(False, 'başlangıç')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ----------------------------------------------------------------- ilan
    def _announce(self, task):
        msg = TaskAnnouncement()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.task_id = task['task_id']
        for pose, pre in ((msg.pickup, 'pickup'), (msg.dropoff, 'dropoff')):
            pose.header = msg.header
            pose.pose.position.x = task[f'{pre}_x']
            pose.pose.position.y = task[f'{pre}_y']
            (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
             pose.pose.orientation.w) = quat_from_yaw(task[f'{pre}_yaw'])
        msg.priority = int(task['priority'])
        msg.description = task['description']
        self.pub_announce.publish(msg)

    def _poll_db(self):
        for task in self.db.open_tasks():
            if not task['announced']:
                self._announce(task)
                self.db.mark_announced(task['task_id'])
                self.get_logger().info(
                    f"Görev ilan edildi: {task['task_id']} '{task['description']}' "
                    f"({task['pickup_x']:.2f},{task['pickup_y']:.2f}) -> "
                    f"({task['dropoff_x']:.2f},{task['dropoff_y']:.2f})")

    def _reannounce(self):
        for task in self.db.open_tasks():
            if task['announced']:
                self._announce(task)

    # ------------------------------------------------------------- servisler
    def _on_submit(self, req, res):
        for name, p in (('pickup', req.pickup), ('dropoff', req.dropoff)):
            if p.header.frame_id not in ('', self.map_frame):
                res.accepted = False
                res.message = f'{name} frame_id "{p.header.frame_id}" desteklenmiyor ' \
                              f'("{self.map_frame}" olmalı)'
                return res

        def pose3(p):
            return (p.pose.position.x, p.pose.position.y, yaw_from_quat(p.pose.orientation))

        res.task_id = self.db.add_task(pose3(req.pickup), pose3(req.dropoff), req.priority,
                                       req.description, stamp=self._now())
        res.accepted = True
        res.message = 'SUBMITTED'
        self._poll_db()   # beklemeden ilan et
        return res

    def _on_report(self, req, res):
        status = TASK_STATUS_NAMES.get(req.status)
        if status is None:
            res.success, res.message = False, f'geçersiz durum {req.status}'
            return res
        res.success = self.db.record_result(req.task_id, req.agent_id, status, req.message,
                                            req.distance_travelled, req.duration_sec,
                                            stamp=self._now())
        res.message = 'kaydedildi' if res.success else 'görev bulunamadı'
        self.get_logger().info(
            f'Sonuç: {req.task_id} {status} ({req.agent_id}, '
            f'{req.distance_travelled:.2f} m, {req.duration_sec:.1f} s)')
        return res

    def _publish_estop(self, engaged, reason):
        msg = FleetEStop()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.engaged = engaged
        msg.source = 'dispatcher'
        msg.reason = reason
        self.pub_estop.publish(msg)

    def _on_set_estop(self, req, res):
        self._publish_estop(req.data, 'operatör')
        res.success = True
        res.message = 'GLOBAL E-STOP AKTİF' if req.data else 'E-Stop serbest'
        # rclpy aynı satırdan farklı seviyede log basmaya izin vermez -> ayrı çağrılar
        if req.data:
            self.get_logger().warn(res.message)
        else:
            self.get_logger().info(res.message)
        return res

    # ------------------------------------------------- hibrit müdahale
    def _command_client(self, agent_id):
        if agent_id not in self.command_clients:
            self.command_clients[agent_id] = self.create_client(
                DeadlockOverride, f'/{agent_id}/{SRV_DEADLOCK_COMMAND}')
        return self.command_clients[agent_id]

    def _on_override(self, req, res):
        """
        Forward a central deadlock rule to every listed agent.

        Yanıt beklenmeden döner (tek iş parçacıklı yürütücüde bloklamamak için);
        ajanların sonucu /fleet/deadlock_events (COMMAND) ile SQLite'a düşer.
        """
        action = ACTION_NAMES.get(req.action)
        if action is None or not req.agent_ids:
            res.success, res.message = False, 'geçersiz komut veya boş agent_ids'
            return res
        sent, missing = [], []
        for agent in req.agent_ids:
            client = self._command_client(agent)
            if not client.service_is_ready():
                missing.append(agent)
                continue
            fwd = DeadlockOverride.Request()
            fwd.agent_ids = [agent]
            fwd.action = req.action
            fwd.priority_agent = req.priority_agent
            fwd.reason = f'override: {req.reason}'
            client.call_async(fwd).add_done_callback(
                lambda f, a=agent: self.get_logger().info(
                    f'override {action} -> {a}: '
                    f'{f.result().message if f.result() else "yanıt yok"}'))
            sent.append(agent)
            self.db.log_deadlock(agent, 'OVERRIDE', action, req.reason or 'operator',
                                 req.priority_agent, source='dispatcher', stamp=self._now())
        res.success = not missing
        res.message = f'{action} iletildi: {sent}'
        if missing:
            res.message += f', ulaşılamadı: {missing}'
        if missing:
            self.get_logger().error(f'DeadlockOverride: {res.message}')
        else:
            self.get_logger().warn(f'DeadlockOverride: {res.message}')
        return res

    def _on_deadlock_event(self, msg):
        if msg.event == DeadlockEvent.OVERRIDE:
            return   # dispatcher zaten yazdı
        self.db.log_deadlock(msg.agent_id, msg.event, msg.action, msg.reason,
                             msg.other_agent_id, msg.pose.x, msg.pose.y, msg.distance,
                             source=msg.agent_id, stamp=self._now())

    # ------------------------------------------------------------- loglama
    def _on_status(self, msg):
        status = TASK_STATUS_NAMES.get(msg.status, str(msg.status))
        task = self.db.get_task(msg.task_id)
        if task and status == 'WORKING' and task['status'] == 'WORKING' \
                and task['agent_id'] and task['agent_id'] != msg.agent_id:
            self.get_logger().error(
                f'ÇAKIŞMA: {msg.task_id} hem {task["agent_id"]} hem {msg.agent_id} tarafından')
        if self.db.update_status(msg.task_id, status, msg.agent_id, msg.message,
                                 stamp=self._now()):
            self.get_logger().info(f'{msg.task_id}: {status} ({msg.agent_id})')

    def _on_runtime(self, msg):
        """
        Log stm32_bridge runtime periodically and on every safety-state change.

        Değişim anahtarı (latched, estop_count, kaynaklar): yalnızca latched'e bakmak,
        kilit açılıp 1 s içinde başka kaynakla yeniden kapandığında (araya latched=false
        mesajı girmeden) yeni kilidi ve kaynağını kaçırıyordu.
        """
        now = self._now()
        key = (msg.estop_latched, msg.estop_count, tuple(sorted(msg.estop_sources)))
        last = self.last_runtime_log.get(msg.agent_id)
        if last is not None and last[1] == key and now - last[0] < self.runtime_log_period:
            return
        self.last_runtime_log[msg.agent_id] = (now, key)
        self.db.log_motor_runtime(msg.agent_id, msg.active_time_s, msg.uptime_s,
                                  msg.estop_count, msg.estop_latched, list(msg.estop_sources),
                                  msg.cmd_watchdog_active, msg.mcu_ok, msg.hardware_mode,
                                  stamp=now)

    def _on_card(self, msg):
        now = self._now()
        if now - self.last_agent_log.get(msg.agent_id, -1e9) < self.agent_log_period:
            return
        self.last_agent_log[msg.agent_id] = now
        self.db.log_agent(msg.agent_id, msg.pose.x, msg.pose.y, msg.pose.theta,
                          msg.battery, msg.state, msg.current_task_id, stamp=now)

    def destroy_node(self):
        self.db.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Dispatcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
