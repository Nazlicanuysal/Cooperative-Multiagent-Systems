"""bridge_core birim testleri: kilitli E-Stop, watchdog'lar, kırpma, çalışma süresi."""

import math

import pytest
from stm32_bridge.bridge_core import POLICY_AUTO, POLICY_MANUAL, sanitize, SafetyCore


def _core(**kw):
    return SafetyCore(cmd_timeout=0.5, max_vx=0.65, min_vx=-0.15, max_wz=1.9, **kw)


# ============================================================ kırpma / NaN
def test_passthrough_within_limits():
    c = _core()
    c.command(0.0, 0.3, -0.5)
    assert c.output(0.1) == (0.3, -0.5, 'ok')


@pytest.mark.parametrize('cmd,expected', [
    ((2.0, 0.0), (0.65, 0.0)), ((-1.0, 0.0), (-0.15, 0.0)),
    ((0.0, 5.0), (0.0, 1.9)), ((0.0, -5.0), (0.0, -1.9))])
def test_clamping(cmd, expected):
    c = _core()
    c.command(0.0, *cmd)
    vx, wz, reason = c.output(0.05)
    assert (vx, wz) == expected and reason == 'ok'


@pytest.mark.parametrize('bad', [(math.nan, 0.1), (0.2, math.inf), (-math.inf, 0.0)])
def test_nonfinite_command_is_zeroed_immediately(bad):
    c = _core()
    c.command(0.0, 0.4, 0.4)
    assert not c.command(0.1, *bad)
    assert c.output(0.1)[:2] == (0.0, 0.0)
    assert c.rejected_nonfinite == 1
    assert sanitize(*bad) == (0.0, 0.0, False)


def test_invalid_limits_rejected():
    with pytest.raises(ValueError):
        SafetyCore(min_vx=0.1)
    with pytest.raises(ValueError):
        SafetyCore(reset_policy='sometimes')


# ======================================================== komut watchdog'u
def test_no_command_yet_outputs_zero():
    assert _core().output(0.0) == (0.0, 0.0, 'watchdog')


def test_cmd_watchdog_zeroes_after_timeout():
    c = _core()
    c.command(0.0, 0.5, 0.0)
    assert c.output(0.5)[2] == 'ok'                 # tam sınırda hâlâ geçerli
    assert c.output(0.51) == (0.0, 0.0, 'watchdog')
    c.command(1.0, 0.2, 0.0)                         # yeni komut -> devam
    assert c.output(1.1) == (0.2, 0.0, 'ok')


def test_hardware_profile_timeout():
    c = SafetyCore(cmd_timeout=0.25)
    c.command(0.0, 0.3, 0.0)
    assert c.output(0.24)[2] == 'ok'
    assert c.output(0.26)[2] == 'watchdog'


# ======================================================= kilitli E-Stop
@pytest.mark.parametrize('source', ['local', 'fleet'])
def test_estop_zeroes_immediately_and_latches(source):
    c = _core()
    c.command(0.0, 0.5, 0.3)
    assert c.set_source(source, True) is True
    assert c.output(0.01) == (0.0, 0.0, 'estop')
    c.set_source(source, False)                     # kaynak bırakıldı...
    c.command(0.1, 0.5, 0.0)
    assert c.output(0.11) == (0.0, 0.0, 'estop')    # ...ama kilit sürüyor (manual)
    assert c.reset() == (True, 'E-Stop serbest bırakıldı')
    c.command(0.2, 0.5, 0.0)
    assert c.output(0.21) == (0.5, 0.0, 'ok')


def test_reset_rejected_while_any_source_active():
    c = _core()
    c.set_source('local', True)
    c.set_source('fleet', True)
    c.set_source('local', False)
    ok, msg = c.reset()
    assert not ok and 'fleet' in msg and c.latched
    c.set_source('fleet', False)
    assert c.reset()[0] and not c.latched


def test_manual_policy_never_auto_releases():
    c = _core(reset_policy=POLICY_MANUAL)
    c.set_source('local', True)
    c.set_source('local', False)
    assert c.latched


def test_auto_on_clear_policy_releases_when_all_sources_clear():
    c = _core(reset_policy=POLICY_AUTO)
    c.set_source('local', True)
    c.set_source('fleet', True)
    c.set_source('local', False)
    assert c.latched                                 # fleet hâlâ aktif
    c.set_source('fleet', False)
    assert not c.latched
    c.command(1.0, 0.3, 0.0)
    assert c.output(1.0)[2] == 'ok'


def test_estop_count_counts_latch_entries_only():
    c = _core()
    c.set_source('local', True)
    c.set_source('fleet', True)                     # zaten kilitli: yeni giriş değil
    assert c.estop_count == 1
    c.set_source('local', False)
    c.set_source('fleet', False)
    c.reset()
    c.set_source('fleet', True)
    assert c.estop_count == 2


def test_unknown_source_rejected():
    with pytest.raises(ValueError):
        _core().set_source('lidar', True)


# ===================================================== MCU kalp atışı
def test_heartbeat_ignored_in_simulation_profile():
    c = _core(require_heartbeat=False)
    c.command(0.0, 0.3, 0.0)
    assert c.mcu_ok(10.0) and c.output(0.1)[2] == 'ok'


def test_heartbeat_loss_latches_in_hardware_profile():
    c = _core(require_heartbeat=True, heartbeat_timeout=0.3)
    c.heartbeat(0.0)
    c.command(0.0, 0.3, 0.0)
    assert c.output(0.2)[2] == 'ok'
    c.command(0.3, 0.3, 0.0)
    assert c.output(0.4) == (0.0, 0.0, 'estop')     # 0.4 s kalp atışı yok
    assert c.active_sources() == ['mcu_heartbeat']
    assert not c.reset()[0]                          # MCU hâlâ sessiz
    c.heartbeat(0.5)
    c.output(0.5)                                    # kaynak temizlenir
    assert c.latched                                 # manual: reset gerekir
    assert c.reset()[0]
    c.command(0.6, 0.3, 0.0)
    assert c.output(0.6)[2] == 'ok'


def test_never_received_heartbeat_is_a_fault_in_hardware():
    c = _core(require_heartbeat=True)
    c.command(0.0, 0.3, 0.0)
    assert c.output(0.0)[2] == 'estop'


# ================================================= motor çalışma süresi
def test_motor_runtime_accumulates_only_while_moving():
    c = _core()
    t = 0.0
    c.command(t, 0.4, 0.0)
    for _ in range(10):                              # 0.0 .. 0.45 hareketli
        c.output(t)
        t += 0.05
        c.command(t, 0.4, 0.0)
    c.command(t, 0.0, 0.0)                           # dur
    for _ in range(10):
        c.output(t)
        t += 0.05
    assert c.active_time == pytest.approx(0.5, abs=1e-9)
    assert c.uptime(t - 0.05) == pytest.approx(0.95)


def test_motor_runtime_stops_during_estop_and_watchdog():
    c = _core()
    c.command(0.0, 0.4, 0.0)
    c.output(0.0)
    c.output(0.1)                                    # 0.1 s hareket
    c.set_source('local', True)
    c.output(0.2)                                    # 0.1 s (0.1 -> 0.2) son çıkış hâlâ hareket
    c.output(0.3)                                    # kilitli -> sayılmaz
    assert c.active_time == pytest.approx(0.2)
    c.set_source('local', False)
    c.reset()
    c.output(2.0)                                    # komut zaman aşımı -> sayılmaz
    c.output(3.0)
    assert c.active_time == pytest.approx(0.2)
