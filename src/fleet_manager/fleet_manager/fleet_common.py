"""Filo düğümlerinin ortak QoS profilleri, topic adları ve yardımcıları."""

import json
import math

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# ------------------------------------------------------------------ topic'ler
TOPIC_AGENT_CARDS = '/fleet/agent_cards'
TOPIC_TASK_ANNOUNCEMENTS = '/fleet/task_announcements'
TOPIC_TASK_STATUS = '/fleet/task_status'
TOPIC_CBAA_BIDS = '/fleet/cbaa_bids'
TOPIC_ESTOP = '/fleet/estop'
SRV_SUBMIT_TASK = '/fleet/submit_task'
SRV_REPORT_RESULT = '/fleet/report_task_result'
SRV_SET_ESTOP = '/fleet/set_estop'
SRV_DEADLOCK_OVERRIDE = '/fleet/deadlock_override'
TOPIC_DEADLOCK_EVENTS = '/fleet/deadlock_events'
TOPIC_MOTOR_RUNTIME = '/fleet/motor_runtime'
# Robot içi (göreli): stm32_bridge kilitli E-Stop durumu (amr_msgs/FleetEStop, latched)
TOPIC_BRIDGE_ESTOP_STATE = 'estop_state'
# Robot içi (göreli): CBAA ajanının kilitlenme komut servisi ve DRPA bulutu
SRV_DEADLOCK_COMMAND = 'deadlock_command'
TOPIC_VIRTUAL_OBSTACLES = 'virtual_obstacles'
TOPIC_VIRTUAL_CLEARING = 'virtual_clearing'
# Robot içi (göreli -> /amr_X/agent_status): CBAA ajanının durumu -> Agent Card
TOPIC_AGENT_STATUS = 'agent_status'

# ---------------------------------------------------------------------- QoS
# E-Stop: geç katılan düğüm de son durumu almalı.
QOS_ESTOP = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Görev ilanları, CBAA teklifleri, görev durumları, Agent Card'lar: kayıpsız.
QOS_RELIABLE = QoSProfile(depth=20, history=HistoryPolicy.KEEP_LAST,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
# Robot içi ajan durumu: son değer kalıcı.
QOS_LATCHED = QOS_ESTOP


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw):
    """(x, y, z, w) döndürür."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


# amr_msgs/srv/DeadlockOverride sabitleri -> isim
ACTION_NAMES = {0: 'HOLD', 1: 'RELEASE', 2: 'YIELD', 3: 'REPLAN'}


def agent_status_json(state, task_id='', mode='idle', priority=0, goal=None):
    """CBAA ajanı -> Agent Card yayıncısı arası robot içi durum."""
    return json.dumps({'state': int(state), 'task_id': task_id, 'mode': mode,
                       'priority': int(priority),
                       'goal': list(goal) if goal is not None else None})
