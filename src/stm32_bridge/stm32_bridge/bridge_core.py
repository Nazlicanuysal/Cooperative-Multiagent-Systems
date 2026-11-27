"""
STM32 köprüsü güvenlik durum makinesi - ROS bağımsız.

Çıkış önceliği (her döngüde, yüksekten düşüğe):
  1. Kilitli E-Stop (latched)            -> (0, 0), sebep 'estop'
  2. Komut watchdog'u (cmd zaman aşımı)  -> (0, 0), sebep 'watchdog'
  3. Son komut, hız sınırlarına kırpılmış -> (vx, wz), sebep 'ok'

E-Stop kaynakları: 'local' (/amr_X/e_stop), 'fleet' (/fleet/estop),
'mcu_heartbeat' (donanım modunda kalp atışı kesilmesi). Herhangi biri aktif
olduğunda kilit anında devreye girer ve kaynak bırakılsa bile kilitli kalır.

Serbest bırakma politikası (reset_policy):
  'manual'        (varsayılan, ISO 13850): kilit yalnızca TÜM kaynaklar pasifken
                  yapılan açık bir reset() çağrısıyla kalkar. Kaynakların
                  temizlenmesi tek başına hareketi yeniden başlatmaz.
  'auto_on_clear' : tüm kaynaklar pasif olduğu anda kilit kendiliğinden kalkar.
Her iki politikada da aktif bir kaynak varken reset() reddedilir.

NaN/inf içeren komut anında sıfır komut olarak kabul edilir.
"""

import math

POLICY_MANUAL = 'manual'
POLICY_AUTO = 'auto_on_clear'
SOURCES = ('local', 'fleet', 'mcu_heartbeat')
MOTION_EPS = 1e-3


def clamp(value, low, high):
    return min(max(value, low), high)


def sanitize(vx, wz):
    """Return (vx, wz, ok); non-finite input becomes (0, 0, False)."""
    if not (math.isfinite(vx) and math.isfinite(wz)):
        return 0.0, 0.0, False
    return float(vx), float(wz), True


class SafetyCore:
    """Kilitli E-Stop, komut/MCU watchdog'u, hız kırpma ve motor çalışma süresi."""

    def __init__(self, cmd_timeout=0.5, max_vx=0.65, min_vx=-0.15, max_wz=1.9,
                 require_heartbeat=False, heartbeat_timeout=0.3,
                 reset_policy=POLICY_MANUAL):
        if reset_policy not in (POLICY_MANUAL, POLICY_AUTO):
            raise ValueError(f'bilinmeyen reset_policy: {reset_policy}')
        if min_vx > 0.0 or max_vx < 0.0 or max_wz < 0.0:
            raise ValueError('hız sınırları sıfırı kapsamalı')
        self.cmd_timeout = cmd_timeout
        self.max_vx, self.min_vx, self.max_wz = max_vx, min_vx, max_wz
        self.require_heartbeat = require_heartbeat
        self.heartbeat_timeout = heartbeat_timeout
        self.reset_policy = reset_policy
        self.sources = {s: False for s in SOURCES}
        self.latched = False
        self.estop_count = 0
        self.last_cmd = None          # (vx, wz, t)
        self.last_heartbeat = None    # t
        self.rejected_nonfinite = 0
        self.active_time = 0.0
        self.start_time = None
        self._last_t = None
        self._last_out = (0.0, 0.0)
        self.last_reason = 'watchdog'

    # ------------------------------------------------------------ E-Stop
    def set_source(self, source, active):
        """Bir E-Stop kaynağını ayarla; aktifse kilitle. Döndürür: kilit yeni mi girdi."""
        if source not in self.sources:
            raise ValueError(f'bilinmeyen kaynak: {source}')
        self.sources[source] = bool(active)
        if active and not self.latched:
            self.latched = True
            self.estop_count += 1
            return True
        if not active and self.reset_policy == POLICY_AUTO and not self.active_sources():
            self.latched = False
        return False

    def active_sources(self):
        return [s for s, a in self.sources.items() if a]

    def reset(self):
        """
        Release the latch explicitly.

        Döndürür: (başarılı, mesaj). Aktif kaynak varken reddedilir.
        """
        active = self.active_sources()
        if active:
            return False, f'aktif E-Stop kaynakları var: {active}'
        if not self.latched:
            return True, 'kilit zaten yok'
        self.latched = False
        return True, 'E-Stop serbest bırakıldı'

    # ---------------------------------------------------------- girdiler
    def command(self, t, vx, wz):
        vx, wz, ok = sanitize(vx, wz)
        if not ok:
            self.rejected_nonfinite += 1
        self.last_cmd = (vx, wz, t)
        return ok

    def heartbeat(self, t):
        self.last_heartbeat = t

    def mcu_ok(self, t):
        if not self.require_heartbeat:
            return True
        return self.last_heartbeat is not None and t - self.last_heartbeat <= \
            self.heartbeat_timeout

    # ------------------------------------------------------------- çıkış
    def output(self, t):
        """
        Compute the safe velocity output at time t and update motor runtime.

        Döndürür: (vx, wz, sebep).
        """
        if self.start_time is None:
            self.start_time = t
        # Donanım modunda kalp atışı kesilmesi bir E-Stop kaynağıdır (kilitlenir).
        if self.require_heartbeat:
            lost = not self.mcu_ok(t)
            if lost != self.sources['mcu_heartbeat']:
                self.set_source('mcu_heartbeat', lost)
        if self.latched:
            out, reason = (0.0, 0.0), 'estop'
        elif self.last_cmd is None or t - self.last_cmd[2] > self.cmd_timeout:
            out, reason = (0.0, 0.0), 'watchdog'
        else:
            vx, wz, _ = self.last_cmd
            out = (clamp(vx, self.min_vx, self.max_vx), clamp(wz, -self.max_wz, self.max_wz))
            reason = 'ok'
        self._accumulate(t, out)
        self.last_reason = reason
        return out[0], out[1], reason

    def _accumulate(self, t, out):
        if self._last_t is not None and t > self._last_t:
            vx, wz = self._last_out
            if abs(vx) > MOTION_EPS or abs(wz) > MOTION_EPS:
                self.active_time += t - self._last_t
        self._last_t = t
        self._last_out = out

    @property
    def last_output(self):
        """Son hesaplanan çıkış (vx, wz)."""
        return self._last_out

    def uptime(self, t):
        return 0.0 if self.start_time is None else max(0.0, t - self.start_time)
