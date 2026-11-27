"""
Merkezi Pano (Dispatcher) için SQLite hafızası - ROS bağımsız.

Tablolar:
  tasks        : görev emirleri ve son durumları (A2A yaşam döngüsü)
  task_events  : her durum değişikliğinin zaman damgalı kaydı
  agent_log    : ajanların periyodik konum / batarya / durum örnekleri
  deadlock_events : I_trap, çatışma ve merkezi DeadlockOverride olayları
  motor_runtime   : stm32_bridge'in periyodik aktif sürüş süresi ve güvenlik durumu
"""

import os
import sqlite3
import uuid

TASK_STATUS_NAMES = {0: 'SUBMITTED', 1: 'WORKING', 2: 'COMPLETED', 3: 'FAILED', 4: 'CANCELED'}
FINAL_STATUSES = ('COMPLETED', 'FAILED', 'CANCELED')

SCHEMA = """
CREATE TABLE IF NOT EXISTS tasks (
    task_id        TEXT PRIMARY KEY,
    pickup_x       REAL NOT NULL,
    pickup_y       REAL NOT NULL,
    pickup_yaw     REAL NOT NULL DEFAULT 0,
    dropoff_x      REAL NOT NULL,
    dropoff_y      REAL NOT NULL,
    dropoff_yaw    REAL NOT NULL DEFAULT 0,
    priority       INTEGER NOT NULL DEFAULT 0,
    description    TEXT NOT NULL DEFAULT '',
    status         TEXT NOT NULL DEFAULT 'SUBMITTED',
    agent_id       TEXT NOT NULL DEFAULT '',
    announced      INTEGER NOT NULL DEFAULT 0,
    created_at     REAL,
    started_at     REAL,
    finished_at    REAL,
    distance_m     REAL,
    duration_s     REAL,
    message        TEXT NOT NULL DEFAULT ''
);
CREATE TABLE IF NOT EXISTS task_events (
    id        INTEGER PRIMARY KEY AUTOINCREMENT,
    task_id   TEXT NOT NULL,
    agent_id  TEXT NOT NULL DEFAULT '',
    status    TEXT NOT NULL,
    message   TEXT NOT NULL DEFAULT '',
    stamp     REAL
);
CREATE TABLE IF NOT EXISTS agent_log (
    id        INTEGER PRIMARY KEY AUTOINCREMENT,
    agent_id  TEXT NOT NULL,
    x         REAL,
    y         REAL,
    theta     REAL,
    battery   REAL,
    state     INTEGER,
    task_id   TEXT NOT NULL DEFAULT '',
    stamp     REAL
);
CREATE TABLE IF NOT EXISTS motor_runtime (
    id             INTEGER PRIMARY KEY AUTOINCREMENT,
    agent_id       TEXT NOT NULL,
    hardware_mode  INTEGER NOT NULL DEFAULT 0,
    active_time_s  REAL,
    uptime_s       REAL,
    estop_count    INTEGER,
    estop_latched  INTEGER,
    estop_sources  TEXT NOT NULL DEFAULT '',
    watchdog       INTEGER,
    mcu_ok         INTEGER,
    stamp          REAL
);
CREATE TABLE IF NOT EXISTS deadlock_events (
    id             INTEGER PRIMARY KEY AUTOINCREMENT,
    agent_id       TEXT NOT NULL DEFAULT '',
    other_agent_id TEXT NOT NULL DEFAULT '',
    event          TEXT NOT NULL,
    action         TEXT NOT NULL DEFAULT '',
    reason         TEXT NOT NULL DEFAULT '',
    x              REAL,
    y              REAL,
    distance       REAL,
    source         TEXT NOT NULL DEFAULT '',
    stamp          REAL
);
"""

DEADLOCK_EVENT_NAMES = {0: 'TRAP', 1: 'CONFLICT', 2: 'CLEAR', 3: 'OVERRIDE', 4: 'COMMAND'}
DEADLOCK_ACTION_NAMES = {0: 'HOLD', 1: 'RELEASE', 2: 'YIELD', 3: 'REPLAN', 255: ''}

TASK_COLUMNS = ('task_id', 'pickup_x', 'pickup_y', 'pickup_yaw', 'dropoff_x', 'dropoff_y',
                'dropoff_yaw', 'priority', 'description', 'status', 'agent_id', 'announced',
                'created_at', 'started_at', 'finished_at', 'distance_m', 'duration_s',
                'message')


class FleetDatabase:
    """İnce SQLite sarmalayıcı. Tek iş parçacığından kullanılmalıdır."""

    def __init__(self, path):
        path = os.path.expanduser(path)
        if path != ':memory:':
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.path = path
        self.conn = sqlite3.connect(path)
        self.conn.executescript(SCHEMA)
        self.conn.commit()

    def close(self):
        self.conn.close()

    # ----------------------------------------------------------------- görevler
    def add_task(self, pickup, dropoff, priority=0, description='', stamp=None,
                 task_id=None):
        """pickup/dropoff: (x, y, yaw). Yeni task_id döndürür."""
        task_id = task_id or 'task_' + uuid.uuid4().hex[:8]
        self.conn.execute(
            'INSERT INTO tasks (task_id, pickup_x, pickup_y, pickup_yaw, dropoff_x, '
            'dropoff_y, dropoff_yaw, priority, description, status, created_at) '
            "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, 'SUBMITTED', ?)",
            (task_id, *map(float, pickup), *map(float, dropoff), int(priority),
             description, stamp))
        self.conn.execute(
            "INSERT INTO task_events (task_id, status, message, stamp) "
            "VALUES (?, 'SUBMITTED', ?, ?)", (task_id, description, stamp))
        self.conn.commit()
        return task_id

    def get_task(self, task_id):
        row = self.conn.execute(
            f'SELECT {", ".join(TASK_COLUMNS)} FROM tasks WHERE task_id = ?',
            (task_id,)).fetchone()
        return dict(zip(TASK_COLUMNS, row)) if row else None

    def open_tasks(self):
        """Henüz bir ajana geçmemiş (SUBMITTED) görevler, öncelik ve sıra ile."""
        rows = self.conn.execute(
            f'SELECT {", ".join(TASK_COLUMNS)} FROM tasks WHERE status = ? '
            'ORDER BY priority DESC, rowid ASC', ('SUBMITTED',)).fetchall()
        return [dict(zip(TASK_COLUMNS, r)) for r in rows]

    def mark_announced(self, task_id):
        self.conn.execute('UPDATE tasks SET announced = 1 WHERE task_id = ?', (task_id,))
        self.conn.commit()

    def update_status(self, task_id, status, agent_id='', message='', stamp=None):
        """
        Durum geçişini uygular. Son durumdaki görev geri alınmaz.

        Döndürür: güncelleme yapıldıysa True.
        """
        task = self.get_task(task_id)
        if task is None:
            return False
        if task['status'] in FINAL_STATUSES:
            return False
        if task['status'] == status and task['agent_id'] == agent_id:
            return False
        sets = ['status = ?', 'message = ?']
        args = [status, message]
        if agent_id:
            sets.append('agent_id = ?')
            args.append(agent_id)
        if status == 'WORKING':
            sets.append('started_at = ?')
            args.append(stamp)
        if status in FINAL_STATUSES:
            sets.append('finished_at = ?')
            args.append(stamp)
        self.conn.execute(f'UPDATE tasks SET {", ".join(sets)} WHERE task_id = ?',
                          (*args, task_id))
        self.conn.execute(
            'INSERT INTO task_events (task_id, agent_id, status, message, stamp) '
            'VALUES (?, ?, ?, ?, ?)', (task_id, agent_id, status, message, stamp))
        self.conn.commit()
        return True

    def record_result(self, task_id, agent_id, status, message, distance, duration,
                      stamp=None):
        """ReportTaskResult: son durum + mesafe/süre istatistikleri."""
        if self.get_task(task_id) is None:
            return False
        self.update_status(task_id, status, agent_id, message, stamp)
        self.conn.execute(
            'UPDATE tasks SET distance_m = ?, duration_s = ?, agent_id = ? '
            'WHERE task_id = ?', (float(distance), float(duration), agent_id, task_id))
        self.conn.commit()
        return True

    def events(self, task_id):
        return self.conn.execute(
            'SELECT agent_id, status, message, stamp FROM task_events WHERE task_id = ? '
            'ORDER BY id', (task_id,)).fetchall()

    # ------------------------------------------------------------------ ajanlar
    def log_agent(self, agent_id, x, y, theta, battery, state, task_id='', stamp=None):
        self.conn.execute(
            'INSERT INTO agent_log (agent_id, x, y, theta, battery, state, task_id, stamp) '
            'VALUES (?, ?, ?, ?, ?, ?, ?, ?)',
            (agent_id, x, y, theta, battery, state, task_id, stamp))
        self.conn.commit()

    # ------------------------------------------------------------ kilitlenme
    def log_deadlock(self, agent_id, event, action='', reason='', other_agent_id='',
                     x=None, y=None, distance=None, source='', stamp=None):
        """event/action: isim ('TRAP', 'HOLD') ya da amr_msgs sabiti (int)."""
        if isinstance(event, int):
            event = DEADLOCK_EVENT_NAMES.get(event, str(event))
        if isinstance(action, int):
            action = DEADLOCK_ACTION_NAMES.get(action, str(action))
        self.conn.execute(
            'INSERT INTO deadlock_events (agent_id, other_agent_id, event, action, reason, '
            'x, y, distance, source, stamp) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
            (agent_id, other_agent_id, event, action, reason, x, y, distance, source, stamp))
        self.conn.commit()

    def deadlock_events(self, agent_id=None):
        cols = ('agent_id', 'other_agent_id', 'event', 'action', 'reason', 'x', 'y',
                'distance', 'source', 'stamp')
        q = f'SELECT {", ".join(cols)} FROM deadlock_events'
        args = ()
        if agent_id:
            q += ' WHERE agent_id = ?'
            args = (agent_id,)
        return [dict(zip(cols, r)) for r in self.conn.execute(q + ' ORDER BY id', args)]

    # --------------------------------------------------------- motor süresi
    def log_motor_runtime(self, agent_id, active_time_s, uptime_s, estop_count,
                          estop_latched, estop_sources=(), watchdog=False, mcu_ok=True,
                          hardware_mode=False, stamp=None):
        self.conn.execute(
            'INSERT INTO motor_runtime (agent_id, hardware_mode, active_time_s, uptime_s, '
            'estop_count, estop_latched, estop_sources, watchdog, mcu_ok, stamp) '
            'VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)',
            (agent_id, int(hardware_mode), float(active_time_s), float(uptime_s),
             int(estop_count), int(estop_latched), ','.join(estop_sources), int(watchdog),
             int(mcu_ok), stamp))
        self.conn.commit()

    def motor_runtime(self, agent_id):
        """Bir ajanın motor_runtime örnekleri (zaman sırasıyla)."""
        cols = ('agent_id', 'hardware_mode', 'active_time_s', 'uptime_s', 'estop_count',
                'estop_latched', 'estop_sources', 'watchdog', 'mcu_ok', 'stamp')
        rows = self.conn.execute(
            f'SELECT {", ".join(cols)} FROM motor_runtime WHERE agent_id = ? ORDER BY id',
            (agent_id,)).fetchall()
        return [dict(zip(cols, r)) for r in rows]
