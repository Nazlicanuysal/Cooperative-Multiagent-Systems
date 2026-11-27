"""fleet_db birim testleri (geçici dosyada SQLite)."""

from fleet_manager.fleet_db import FleetDatabase


def _db(tmp_path):
    return FleetDatabase(str(tmp_path / 'sub' / 'fleet.db'))


def test_creates_directory_and_adds_task(tmp_path):
    db = _db(tmp_path)
    tid = db.add_task((1.0, 2.0, 0.0), (3.0, 4.0, 1.57), priority=2, description='P1->A',
                      stamp=10.0)
    t = db.get_task(tid)
    assert t['status'] == 'SUBMITTED' and t['priority'] == 2
    assert (t['pickup_x'], t['dropoff_yaw']) == (1.0, 1.57)
    assert [r['task_id'] for r in db.open_tasks()] == [tid]


def test_lifecycle_and_final_state_is_sticky(tmp_path):
    db = _db(tmp_path)
    tid = db.add_task((0, 0, 0), (1, 1, 0))
    assert db.update_status(tid, 'WORKING', 'amr_1', stamp=5.0)
    assert db.open_tasks() == []
    assert db.record_result(tid, 'amr_1', 'COMPLETED', 'ok', 7.5, 30.0, stamp=35.0)
    assert not db.update_status(tid, 'FAILED', 'amr_2')
    t = db.get_task(tid)
    assert (t['status'], t['agent_id'], t['distance_m'], t['duration_s']) == \
        ('COMPLETED', 'amr_1', 7.5, 30.0)
    assert [e[1] for e in db.events(tid)] == ['SUBMITTED', 'WORKING', 'COMPLETED']


def test_open_tasks_ordered_by_priority(tmp_path):
    db = _db(tmp_path)
    low = db.add_task((0, 0, 0), (1, 1, 0), priority=0)
    high = db.add_task((0, 0, 0), (1, 1, 0), priority=5)
    assert [r['task_id'] for r in db.open_tasks()] == [high, low]


def test_unknown_task_is_rejected(tmp_path):
    db = _db(tmp_path)
    assert not db.update_status('nope', 'WORKING')
    assert not db.record_result('nope', 'amr_1', 'COMPLETED', '', 0, 0)


def test_deadlock_events_accept_names_and_constants(tmp_path):
    db = _db(tmp_path)
    db.log_deadlock('amr_2', 1, 2, 'priority', 'amr_1', 3.0, 0.0, 1.7, 'drpa', 12.0)
    db.log_deadlock('amr_1', 'OVERRIDE', 'HOLD', 'operator', source='dispatcher')
    ev = db.deadlock_events()
    assert [(e['event'], e['action']) for e in ev] == [('CONFLICT', 'YIELD'),
                                                       ('OVERRIDE', 'HOLD')]
    assert ev[0]['other_agent_id'] == 'amr_1' and ev[0]['distance'] == 1.7
    assert [e['agent_id'] for e in db.deadlock_events('amr_1')] == ['amr_1']


def test_motor_runtime_rows(tmp_path):
    db = _db(tmp_path)
    db.log_motor_runtime('amr_1', 1.5, 10.0, 0, False, stamp=1.0)
    db.log_motor_runtime('amr_1', 4.0, 15.0, 1, True, ['local', 'fleet'], True, True,
                         stamp=2.0)
    db.log_motor_runtime('amr_2', 0.0, 5.0, 0, False, stamp=2.0)
    rows = db.motor_runtime('amr_1')
    assert [r['active_time_s'] for r in rows] == [1.5, 4.0]
    assert rows[1]['estop_sources'] == 'local,fleet' and rows[1]['estop_latched'] == 1
    assert len(db.motor_runtime('amr_2')) == 1
